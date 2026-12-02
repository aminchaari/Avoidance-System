const ws = new WebSocket(`ws://${location.host}/ws`);

const FIELD_W = 3.0; // meters
const FIELD_H = 2.0; // meters
const ROBOT_SIZE = 0.30; // 30 cm x 30 cm
const OPP_RADIUS = 0.15 * Math.SQRT2; // 15 * sqrt(2) cm circumscribing 30x30 cm

function drawArrow(ctx, x1, y1, x2, y2, color) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy);
  if (len < 2) return;
  const angle = Math.atan2(dy, dx);
  const head = Math.min(10, len * 0.4);

  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();

  ctx.beginPath();
  ctx.moveTo(x2, y2);
  ctx.lineTo(x2 - head * Math.cos(angle - Math.PI / 6), y2 - head * Math.sin(angle - Math.PI / 6));
  ctx.lineTo(x2 - head * Math.cos(angle + Math.PI / 6), y2 - head * Math.sin(angle + Math.PI / 6));
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function drawSquare(ctx, px, py, sizePx, theta, fill, stroke) {
  ctx.save();
  ctx.translate(px, py);
  ctx.rotate(-theta);
  ctx.fillStyle = fill;
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 2.5;
  ctx.fillRect(-sizePx / 2, -sizePx / 2, sizePx, sizePx);
  ctx.strokeRect(-sizePx / 2, -sizePx / 2, sizePx, sizePx);
  ctx.restore();
}

function drawField(data) {
  const canvas = document.getElementById('field-canvas');
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  if (rect.width === 0 || rect.height === 0) return;

  if (canvas.width !== Math.round(rect.width) || canvas.height !== Math.round(rect.height)) {
    canvas.width = Math.round(rect.width);
    canvas.height = Math.round(rect.height);
  }

  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  const scale = canvas.width / FIELD_W;
  const toPx = (x, y) => [x * scale, canvas.height - y * scale];

  // Prediction: 30x30 cm blue square
  if (data['pred-x'] !== undefined && data['pred-y'] !== undefined) {
    const [px, py] = toPx(data['pred-x'], data['pred-y']);
    const theta = data['pred-theta'] ?? 0;
    drawSquare(ctx, px, py, ROBOT_SIZE * scale, theta, 'rgba(59, 130, 246, 0.55)', '#000000');
  }

  // My robot: 30x30 cm green square + velocity arrow
  if (data['odom-x'] !== undefined && data['odom-y'] !== undefined) {
    const [px, py] = toPx(data['odom-x'], data['odom-y']);
    const theta = data['odom-theta'] ?? 0;
    drawSquare(ctx, px, py, ROBOT_SIZE * scale, theta, 'rgba(34, 197, 94, 1.0)', '#000000');
    const vx = data['speed-vx'] ?? 0;
    const vy = data['speed-vy'] ?? 0;
    drawArrow(ctx, px, py, px + vx * 0.4 * scale, py - vy * 0.4 * scale, '#000000');
  }

  // Adversary: red circle with radius 15*sqrt(2) cm + velocity arrow
  if (data['opp-x'] !== undefined && data['opp-y'] !== undefined) {
    const [px, py] = toPx(data['opp-x'], data['opp-y']);
    const rPx = OPP_RADIUS * scale;
    ctx.save();
    ctx.fillStyle = 'rgba(213, 0, 0, 0.85)';
    ctx.strokeStyle = '#000000';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(px, py, rPx, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    const vx = data['opp-vx'] ?? 0;
    const vy = data['opp-vy'] ?? 0;
    drawArrow(ctx, px, py, px + vx * 0.4 * scale, py - vy * 0.4 * scale, '#ef4444');
  }
}

ws.onmessage = (event) => {
  const data = JSON.parse(event.data);

  for (const [id, value] of Object.entries(data)) {
    if (id === 'logs' && Array.isArray(value)) {
      const container = document.getElementById('log-container');
      if (!container) continue;
      for (const entry of value) {
        const line = document.createElement('div');
        line.textContent = typeof entry === 'string'
          ? entry
          : `[${entry.time ?? ''}] [${entry.level ?? 'INFO'}] ${entry.node ?? ''}: ${entry.msg ?? ''}`;
        container.appendChild(line);
      }
      while (container.children.length > 200) {
        container.removeChild(container.firstChild);
      }
      container.scrollTop = container.scrollHeight;
      continue;
    }

    const el = document.getElementById(id);
    if (el && (typeof value === 'string' || typeof value === 'number' || typeof value === 'boolean')) {
      el.textContent = typeof value === 'number' && !Number.isInteger(value)
        ? value.toFixed(2)
        : String(value);
    }
  }

  drawField(data);
};
