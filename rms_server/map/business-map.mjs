import { readFileSync } from 'node:fs';
import YAML from 'yaml';

const numberId = (number) => String(number).padStart(2, '0');

export function loadBusinessMap(fixtures) {
  const layout = YAML.parse(readFileSync(new URL('factory_layout.yaml', import.meta.url), 'utf8'));
  const zones = Object.entries(layout.zones).map(([id, zone]) => ({ id, ...zone }));
  const stations = Object.entries(layout.stations).map(([id, station]) => {
    if (!Object.hasOwn(layout.zones, station.zone_id)) {
      throw new Error(`Unknown zone ${station.zone_id} for station ${id}`);
    }
    const [x_m, y_m, yaw_rad] = station.pose;
    const entry = { id, zone_id: station.zone_id, type: station.type, pose: { x_m, y_m, yaw_rad } };
    if (station.type === 'workstation') {
      if (fixtures[station.fixture_id]?.type !== 'workstation' ||
          station.handover_surface?.length !== 3 || !station.handover_surface.every(Number.isFinite)) {
        throw new Error(`Invalid workstation fixture or handover surface for ${id}`);
      }
      const [x_m, y_m, z_m] = station.handover_surface;
      entry.cells = fixtures[station.fixture_id].cells;
      entry.name = station.name;
      entry.fixture_id = station.fixture_id;
      entry.handover_surface = { x_m, y_m, z_m };
    }
    return entry;
  });
  const slots = [];
  const racks = Object.entries(layout.racks).map(([id, rack]) => {
    if (fixtures[rack.fixture_id]?.type !== 'rack' || !Object.hasOwn(layout.zones, rack.zone_id)) {
      throw new Error(`Unknown rack fixture or zone for ${id}`);
    }
    for (const [columnIndex, column] of rack.columns.entries()) {
      const station = layout.stations[column.station_id];
      if (station?.type !== 'rack_access' || station.zone_id !== rack.zone_id) {
        throw new Error(`Invalid access station ${column.station_id} for ${id}`);
      }
      const pickStation = `PICK-${id.slice(5)}-C${numberId(columnIndex + 1)}`;
      stations.push({
        id: pickStation, zone_id: rack.zone_id, type: 'pick_staging',
        pose: {
          x_m: Number((rack.center[0] + column.x_offset + 0.1).toFixed(3)),
          y_m: 4.10, yaw_rad: 1.570796,
        },
      });
      for (const [levelIndex, z_m] of rack.level_heights.entries()) {
        const level = levelIndex + 1;
        const columnNumber = columnIndex + 1;
        slots.push({
          id: `${id}-L${numberId(level)}-C${numberId(columnNumber)}`,
          rack_id: id, zone_id: rack.zone_id, station_id: column.station_id,
          pick_station_id: pickStation,
          level, column: columnNumber,
          position: { x_m: rack.center[0] + column.x_offset, y_m: rack.center[1], z_m },
        });
      }
    }
    return { id, fixture_id: rack.fixture_id, zone_id: rack.zone_id };
  });
  return { map_id: layout.map_id, frame_id: layout.frame_id, zones, stations, racks, slots };
}
