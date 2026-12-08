import { readFileSync } from 'node:fs';
import mqtt from 'mqtt';
import Ajv from 'ajv/dist/2020.js';

const load = (name) => JSON.parse(readFileSync(new URL(name, import.meta.url), 'utf8'));
const ajv = new Ajv({ validateFormats: false, strictTypes: false });
const definitions = {
  state: ajv.compile(load('../../protocols/schema/robot_state.schema.json')),
  ack: ajv.compile(load('../../protocols/schema/robot_order_ack.schema.json')),
  connection: ajv.compile(load('../../protocols/schema/robot_connection.schema.json')),
};

export function connectTelemetry(url, onChange, onOrderFeedback, onTaskSnapshot) {
  const robots = new Map();
  const client = mqtt.connect(url, { protocolVersion: 5, connectTimeout: 5000 });
  let connected = false;
  client.on('connect', () => {
    client.subscribe(['rms/robot/+/state', 'rms/robot/+/connection', 'rms/robot/+/order/ack'], { qos: 1 }, (error) => {
      connected = !error;
      onChange();
    });
  });
  client.on('close', () => {
    connected = false;
    robots.clear();
    onChange();
  });
  client.on('error', (error) => console.error('MQTT', error.message));
  client.on('message', (topic, payload, packet) => {
    const match = /^rms\/robot\/([A-Za-z0-9_-]+)\/(state|connection|order\/ack)$/.exec(topic);
    if (!match || payload.length > 16_384) return;
    const [, id, type] = match;
    let value;
    try {
      value = JSON.parse(payload);
    } catch {
      return;
    }
    if (value?.robot_id !== id) return;
    if (type === 'order/ack') {
      if (definitions.ack(value)) onOrderFeedback(value);
      return;
    }
    if (!definitions[type](value)) return;
    const robot = robots.get(id) ?? { id, online: null, state: null, expires: 0 };
    if (type === 'connection') {
      robot.online = value.online;
      if (!value.online) robot.expires = 0;
    } else {
      robot.state = value;
      const ttl = Math.min(packet.properties?.messageExpiryInterval ?? 5, 5);
      robot.expires = Date.now() + ttl * 1000;
      if (robot.online === true && ttl > 0 && Object.hasOwn(value, 'task')) {
        onTaskSnapshot(id, value.task);
      }
    }
    robots.set(id, robot);
    onChange();
  });

  return {
    snapshot() {
      const now = Date.now();
      return {
        brokerConnected: connected,
        robots: [...robots.values()].sort((a, b) => a.id.localeCompare(b.id)).map((robot) => ({
          id: robot.id,
          online: connected && robot.online !== null
            ? robot.online && robot.expires > now : null,
          heartbeat: !connected || robot.online === null ? 'unknown'
            : robot.expires > now ? 'fresh' : 'stale',
          state: connected && robot.online !== false && robot.expires > now ? robot.state : null,
        })),
      };
    },
    canDispatch(id) {
      const robot = robots.get(id);
      return connected && robot?.online === true && robot.expires > Date.now();
    },
    sendOrder(order) {
      return client.publishAsync(`rms/robot/${order.robot_id}/order`, JSON.stringify(order), {
        qos: 2, retain: false, properties: { messageExpiryInterval: 15 },
      });
    },
    close() {
      client.end(true);
    },
  };
}
