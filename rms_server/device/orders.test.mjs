import test from 'node:test';
import { readFileSync } from 'node:fs';
import Ajv from 'ajv/dist/2020.js';
import assert from 'node:assert/strict';
import { loadBusinessMap } from '../map/business-map.mjs';
import { createOrders } from './orders.mjs';

const validate = new Ajv().compile(JSON.parse(readFileSync(
  new URL('../../protocols/schema/robot_order.schema.json', import.meta.url), 'utf8',
)));
const rack = { type: 'rack' };
const layout = loadBusinessMap({ rack_a: rack, rack_b: rack, rack_c: rack });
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
