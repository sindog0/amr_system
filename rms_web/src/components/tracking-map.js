export function createTrackingMap(canvas) {
  let mapImage;
  let config;
  function draw(pose) {
    if (!mapImage) return;
    const ctx = canvas.getContext('2d');
    ctx.putImageData(mapImage, 0, 0);
    if (pose?.frame_id !== 'map') return;
    const [ox, oy, angle] = config.origin;
    const dx = pose.x_m - ox;
    const dy = pose.y_m - oy;
    const x = (Math.cos(angle) * dx + Math.sin(angle) * dy) / config.resolution;
    const y = canvas.height - (-Math.sin(angle) * dx + Math.cos(angle) * dy) / config.resolution;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle - pose.yaw_rad);
    ctx.beginPath();
    ctx.moveTo(8, 0);
    ctx.lineTo(-6, 5);
    ctx.lineTo(-6, -5);
    ctx.closePath();
    ctx.fillStyle = '#55e0ad';
    ctx.strokeStyle = '#0b2b2b';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fill();
    ctx.restore();
  }

  function parseMap(buffer) {
    const bytes = new Uint8Array(buffer);
    let offset = 0;
    const token = () => {
      for (;;) {
        while (offset < bytes.length && bytes[offset] <= 32) offset++;
        if (bytes[offset] !== 35) break;
        while (offset < bytes.length && bytes[offset] !== 10) offset++;
      }
      const start = offset;
      while (offset < bytes.length && bytes[offset] > 32) offset++;
      return new TextDecoder().decode(bytes.subarray(start, offset));
    };
    const magic = token();
    const width = Number(token()), height = Number(token()), max = Number(token());
    offset += bytes[offset] === 13 && bytes[offset + 1] === 10 ? 2 : 1;
    if (magic !== 'P5' || !width || !height || max !== 255 || bytes.length - offset !== width * height) {
      throw new Error('Unsupported PGM map');
    }
    const image = new ImageData(width, height);
    for (let i = 0; i < width * height; i++) {
      const value = bytes[offset + i];
      const line = i % width % 20 === 0 || Math.floor(i / width) % 20 === 0;
      const color = value < 90 ? [85, 116, 155]
        : value < 205 ? [24, 35, 55]
        : line ? [26, 47, 71] : [14, 30, 48];
      image.data.set(color, i * 4);
      image.data[i * 4 + 3] = 255;
    }
    canvas.width = width;
    canvas.height = height;
    return image;
  }


  return {
    load(buffer, metadata) {
      config = metadata;
      mapImage = parseMap(buffer);
    },
    draw,
    showError() {
      canvas.replaceWith('地图读取失败');
    },
  };
}
