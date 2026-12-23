import { randomUUID } from 'node:crypto';

const terminal = new Set(['succeeded', 'failed', 'rejected', 'canceled', 'interrupted']);
const rank = { submitted: 0, accepted: 1, executing: 2, canceling: 3 };

function copyTaskFields(record, task) {
  for (const key of ['lifecycle', 'step', 'error_code', 'severity', 'nav_error_code']) {
    if (Object.hasOwn(task, key)) record[key] = task[key];
  }
}

export function createOrders(layout, telemetry, onChange) {
  const records = new Map();
  const latest = new Map();
  const confirmedAt = new WeakMap();
  const cancelAttempts = new WeakMap();
  const freshnessMs = 5000;

  function view(record) {
    if (!record || terminal.has(record.status) || record.status === 'submitted') return record;
    return {
      ...record,
      cancel_pending: cancelAttempts.has(record),
      status_confirmed: telemetry.canDispatch(record.robot_id) &&
        Date.now() - confirmedAt.get(record) <= freshnessMs,
    };
  }

  function update(record, status, reason, timestamp) {
    Object.assign(record, { status, reason, timestamp });
    confirmedAt.set(record, Date.now());
    if (terminal.has(status) || status === 'canceling' || reason === 'nav2_cancel_rejected') {
      cancelAttempts.delete(record);
      delete record.cancel_error;
    }
    onChange();
  }
  const stations = new Map(layout.stations.map((station) => [station.id, station]));
  const slots = new Map(layout.slots.map((slot) => [slot.id, slot]));

  return {
    async dispatch(input) {
      const { robot_id, station_id, slot_id, type = 'navigate' } = input ?? {};
      if (typeof robot_id !== 'string' || !/^[A-Za-z0-9_-]+$/.test(robot_id) ||
          (station_id !== undefined && typeof station_id !== 'string') ||
          (slot_id !== undefined && typeof slot_id !== 'string') ||
          (station_id === undefined) === (slot_id === undefined)) {
        return [400, { error: 'Provide robot_id and exactly one station_id or slot_id' }];
      }
      const pick = type === 'navigate_and_pick';
      if (type !== 'navigate' && !pick) return [400, { error: 'Unsupported order type' }];
      const slot = slot_id === undefined ? undefined : slots.get(slot_id);
      if (slot_id && !slot) return [404, { error: 'Unknown slot' }];
      if (pick && !slot?.pick_station_id) return [400, { error: 'Unsupported pickup slot' }];
      const station = stations.get(pick ? slot.pick_station_id : slot?.station_id ?? station_id);
      if (!station) return [404, { error: 'Unknown station or slot' }];
      if (!telemetry.canDispatch(robot_id)) return [409, { error: 'Robot heartbeat is unavailable' }];
      const previous = latest.get(robot_id);
      if (previous && !terminal.has(previous.status)) {
        return [409, { error: 'Robot has an unfinished order', order_id: previous.order_id }];
      }
      const order = {
        robot_id, order_id: randomUUID(), type, station_id: station.id,
        ...(slot ? { slot_id: slot.id } : {}),
        target: { frame_id: layout.frame_id, ...station.pose },
        expires_at_ms: Date.now() + 15_000,
      };
      const record = { ...order, status: 'submitted', reason: '', timestamp: new Date().toISOString() };
      records.set(order.order_id, record);
      latest.set(robot_id, record);
      if (records.size > 256) {
        for (const [id, candidate] of records) {
          if (terminal.has(candidate.status) && latest.get(candidate.robot_id) !== candidate) {
            records.delete(id);
            break;
          }
        }
      }
      onChange();
      // MQTT QoS 2 acknowledges delivery to the broker. The robot's feedback is separate.
      telemetry.sendOrder(order).catch(() => {
        if (record.status !== 'submitted') return;
        Object.assign(record, { status: 'failed', reason: 'mqtt_publish_failed', timestamp: new Date().toISOString() });
        onChange();
      });
      return [202, record];
    },
    cancel(id) {
      const record = records.get(id);
      if (!record) return [404, { error: 'Order not found' }];
      if (record.status === 'canceling' || cancelAttempts.has(record)) return [202, view(record)];
      if (!['accepted', 'executing'].includes(record.status)) {
        return [409, { error: 'Order is not executing' }];
      }
      if (!telemetry.canDispatch(record.robot_id)) return [409, { error: 'Robot heartbeat is unavailable' }];

      const attempt = { cancel_id: randomUUID(), expires_at_ms: Date.now() + 15_000 };
      const command = { ...attempt, robot_id: record.robot_id, order_id: id, type: 'cancel' };
      cancelAttempts.set(record, attempt);
      delete record.cancel_error;
      onChange();
      telemetry.sendOrder(command).catch(() => {
        if (cancelAttempts.get(record) !== attempt) return;
        cancelAttempts.delete(record);
        record.cancel_error = 'mqtt_publish_failed';
        onChange();
      });
      return [202, view(record)];
    },
    receive(event) {
      const record = records.get(event.order_id);
      if (!record || record.robot_id !== event.robot_id || terminal.has(record.status)) return;
      if (event.status === 'cancel_rejected') {
        if (cancelAttempts.get(record)?.cancel_id === event.cancel_id) {
          cancelAttempts.delete(record);
          record.cancel_error = event.reason || 'cancel_request_failed';
          onChange();
        }
        return;
      }
      const cancelRejected = record.status === 'canceling' && event.status === 'executing' &&
        event.reason === 'nav2_cancel_rejected';
      const eventRank = rank[event.status] ?? Infinity;
      if (!cancelRejected && eventRank < rank[record.status]) return;
      copyTaskFields(record, event);
      update(record, event.status, event.reason, event.timestamp);
    },
    reconcile(robotId, task) {
      const record = latest.get(robotId);
      if (!record || terminal.has(record.status)) return;
      if (task?.order_id !== record.order_id) {
        // Give an acknowledgement time to cross a telemetry snapshot already in flight.
        if (record.status !== 'submitted' && Date.now() - confirmedAt.get(record) > freshnessMs) {
          update(record, 'interrupted', 'task_no_longer_active', new Date().toISOString());
        }
        return;
      }

      const timestamp = new Date().toISOString();
      copyTaskFields(record, task);
      switch (task.state) {
        case 'SUCCEEDED':
          update(record, 'succeeded', task.detail || '', timestamp);
          break;
        case 'CANCELED':
          update(record, 'canceled', '', timestamp);
          break;
        case 'FAILED': {
          const rejected = task.detail === 'NAV2_REJECTED';
          update(record, rejected ? 'rejected' : 'failed',
            rejected ? 'nav2_rejected' : task.detail || 'nav2_failed', timestamp);
          break;
        }
        case 'CANCELING':
          if (record.status !== 'canceling') update(record, 'canceling', '', timestamp);
          else confirmedAt.set(record, Date.now());
          break;
        case 'DOCKING':
        case 'PICKING':
          if (record.status !== 'canceling') update(record, 'executing', task.state, timestamp);
          else confirmedAt.set(record, Date.now());
          break;
        case 'NAVIGATING':
          if (record.status === 'canceling' && task.detail) {
            update(record, 'executing', 'nav2_cancel_rejected', timestamp);
          } else if (record.status === 'submitted' || record.status === 'accepted') {
            update(record, 'executing', '', timestamp);
          } else {
            confirmedAt.set(record, Date.now());
          }
          break;
        case 'WAITING_NAV_ACCEPT':
          break;
      }
    },
    get(id) {
      return view(records.get(id));
    },
    latest(id) {
      return view(latest.get(id)) ?? null;
    },
    expire() {
      for (const record of latest.values()) {
        const attempt = cancelAttempts.get(record);
        if (attempt && Date.now() > attempt.expires_at_ms + freshnessMs) {
          cancelAttempts.delete(record);
          record.cancel_error = 'cancel_no_ack';
        }
        if (record.status === 'submitted' && Date.now() > record.expires_at_ms + 5000) {
          Object.assign(record, { status: 'failed', reason: 'no_robot_ack', timestamp: new Date().toISOString() });
        }
      }
    },
  };
}
