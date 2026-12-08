import { readFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import YAML from 'yaml';

export function loadOccupancyMap(yamlPath) {
  if (!yamlPath) throw new Error('Set RMS_MAP_YAML to the ROS occupancy map YAML path');

  const path = resolve(yamlPath);
  const { image, origin, resolution, factory_fixtures } = YAML.parse(readFileSync(path, 'utf8')) ?? {};
  if (typeof image !== 'string' || !image || !Array.isArray(origin) ||
      origin.length !== 3 || !origin.every(Number.isFinite) ||
      !Number.isFinite(resolution) || resolution <= 0) {
    throw new Error(`Invalid occupancy map configuration: ${path}`);
  }

  return {
    pgm: readFileSync(resolve(dirname(path), image)),
    origin,
    resolution,
    fixtures: factory_fixtures ?? {},
  };
}
