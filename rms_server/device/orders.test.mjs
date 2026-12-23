import { fileURLToPath } from 'node:url';
import { loadOccupancyMap } from '../map/occupancy-map.mjs';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import Ajv from 'ajv/dist/2020.js';
import assert from 'node:assert/strict';
import { loadBusinessMap } from '../map/business-map.mjs';
import { createOrders } from './orders.mjs';

const validate = new Ajv().compile(JSON.parse(readFileSync(
  new URL('../../protocols/schema/robot_order.schema.json', import.meta.url), 'utf8',
)));
const map = loadOccupancyMap(fileURLToPath(new URL(
  '../../robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.yaml', import.meta.url,
)));
const layout = loadBusinessMap(map.fixtures);
const request = { robot_id: 'test', slot_id: 'RACK-B-L01-C02' };
const pick = { ...request, type: 'navigate_and_pick' };

test('pick uses staging, tracks docking and picking, and preserves normal navigation', async () => {
  const sent = [];
  const orders = createOrders(layout, {
    canDispatch: () => true, sendOrder: async order => sent.push(order),
  }, () => {});
  assert.equal((await orders.dispatch({ ...pick, slot_id: 'RACK-B-L04-C02' }))[0], 404);
  assert.equal(sent.length, 0);
  const [status, order] = await orders.dispatch(pick);
  assert.equal(status, 202);
  assert.ok(validate(sent[0]));
  assert.equal(validate({ ...sent[0], station_id: 'ACCESS-B-C02' }), false);
  assert.equal(sent[0].station_id, 'PICK-B-C02');
  assert.equal(sent[0].type, pick.type);
  assert.equal((await orders.dispatch(request))[0], 409);
  for (const state of ['DOCKING', 'PICKING', 'SUCCEEDED']) {
    orders.reconcile('test', { order_id: order.order_id, state, detail: 'ok' });
    if (state !== 'SUCCEEDED') assert.equal(orders.latest('test').reason, state);
  }
  assert.equal(orders.latest('test').status, 'succeeded');
  assert.equal((await orders.dispatch(request))[0], 202);
  assert.ok(validate(sent[1]));
  assert.equal(sent[1].station_id, 'ACCESS-B-C02');
  assert.equal(sent[1].type, 'navigate');
});

test('each pickup column resolves to its own staging pose', async () => {
  const stations = new Set();
  for (const slot of layout.slots) {
    const orders = createOrders(layout, {
      canDispatch: () => true, sendOrder: async () => {},
    }, () => {});
    const [code, order] = await orders.dispatch({ ...pick, slot_id: slot.id });
    assert.equal(code, 202);
    assert.ok(validate(order));
    assert.equal(order.slot_id, slot.id);
    assert.equal(order.station_id, slot.pick_station_id);
    assert.ok(Math.abs(order.target.x_m - slot.position.x_m - 0.1) < 1e-6);
    stations.add(order.station_id);
  }
  assert.equal(stations.size, 9);
});

test('workstations route to free floor facing the handover surface', async () => {
  const stations = layout.stations.filter(s => s.type === 'workstation');
  assert.equal(stations.length, 4);
  const [, w, h] = /^P5\s+(\d+)\s+(\d+)\s+255\s/.exec(map.pgm.toString('ascii', 0, 64));
  const pixels = map.pgm.subarray(-w * h);
  for (const station of stations) {
    const orders = createOrders(layout, {
      canDispatch: () => true, sendOrder: async () => {},
    }, () => {});
    const input = { robot_id: 'test', station_id: station.id };
    assert.equal((await orders.dispatch({ ...input, type: 'navigate_and_pick' }))[0], 400);
    const [code, order] = await orders.dispatch(input);
    assert.equal(code, 202);
    assert.ok(validate(order));
    const { x_m, y_m, yaw_rad } = order.target;
    const [row, col, height, width] = station.cells;
    const cx = Math.round((x_m - map.origin[0]) / map.resolution);
    const cy = Math.round(h - (y_m - map.origin[1]) / map.resolution);
    assert.equal(cx, col + width / 2);
    assert.ok(cy < row && Math.abs(yaw_rad + Math.PI / 2) < 1e-5);
    for (let y = cy - 12; y <= cy + 12; ++y) {
      assert.ok(pixels.subarray(y * w + cx - 12, y * w + cx + 13).every(v => v > 205));
    }
    assert.equal(pixels[(row + height / 2) * w + cx], 0);
    assert.equal(station.handover_surface.x_m, x_m);
    assert.ok(Math.abs(y_m - station.handover_surface.y_m - 0.92) < 1e-6);
  }
});

test('failed step and fault survive both MQTT ack and snapshot recovery', async () => {
  for (const route of ['ack', 'snapshot']) {
    const orders = createOrders(layout, {
      canDispatch: () => true, sendOrder: async () => {},
    }, () => {});
    const [, order] = await orders.dispatch(pick);
    const metadata = {
      order_id: order.order_id, lifecycle: 'FAILED', step: 'LIFT',
      error_code: 'ARM_004', severity: 3, nav_error_code: 0,
    };
    if (route === 'ack') {
      orders.receive({ ...metadata, robot_id: 'test', status: 'failed',
        reason: 'LIFT_END_STATE_MISMATCH', timestamp: new Date().toISOString() });
    } else {
      orders.reconcile('test', { ...metadata, state: 'FAILED', detail: 'LIFT_END_STATE_MISMATCH' });
    }
    const result = orders.get(order.order_id);
    assert.equal(result.status, 'failed');
    for (const [key, value] of Object.entries(metadata)) assert.equal(result[key], value);
  }
});
