import { randomUUID } from 'node:crypto';

const terminal = new Set(['succeeded', 'failed', 'rejected', 'canceled']);
const rank = { submitted: 0, accepted: 1, executing: 2 };

export function createOrders(layout, telemetry, onChange) {
  const records = new Map();
  const latest = new Map();
  const stations = new Map(layout.stations.map((station) => [station.id, station]));
  const slots = new Map(layout.slots.map((slot) => [slot.id, slot]));

  return {
    async dispatch(input) {
      const { robot_id, station_id, slot_id } = input ?? {};
      if (typeof robot_id !== 'string' || !/^[A-Za-z0-9_-]+$/.test(robot_id) ||
          (station_id !== undefined && typeof station_id !== 'string') ||
          (slot_id !== undefined && typeof slot_id !== 'string') ||
          (station_id === undefined) === (slot_id === undefined)) {
        return [400, { error: 'Provide robot_id and exactly one station_id or slot_id' }];
      }
      const slot = slot_id === undefined ? undefined : slots.get(slot_id);
      const station = stations.get(slot?.station_id ?? station_id);
      if (!station) return [404, { error: 'Unknown station or slot' }];
      if (!telemetry.canDispatch(robot_id)) return [409, { error: 'Robot heartbeat is unavailable' }];
      const previous = latest.get(robot_id);
      if (previous && !terminal.has(previous.status)) {
        return [409, { error: 'Robot has an unfinished order', order_id: previous.order_id }];
      }
      const order = {
        robot_id, order_id: randomUUID(), type: 'navigate', station_id: station.id,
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
    receive(event) {
      const record = records.get(event.order_id);
      if (!record || record.robot_id !== event.robot_id || terminal.has(record.status) ||
          (rank[event.status] ?? 3) < rank[record.status]) return;
      Object.assign(record, { status: event.status, reason: event.reason, timestamp: event.timestamp });
      onChange();
    },
    get(id) {
      return records.get(id);
    },
    latest(id) {
      return latest.get(id) ?? null;
    },
    expire() {
      for (const record of latest.values()) {
        if (record.status === 'submitted' && Date.now() > record.expires_at_ms + 5000) {
          Object.assign(record, { status: 'failed', reason: 'no_robot_ack', timestamp: new Date().toISOString() });
        }
      }
    },
  };
}
