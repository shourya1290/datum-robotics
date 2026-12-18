/* global Buffer, setInterval, console */
import crypto from 'node:crypto';
import http from 'node:http';

const PORT = 8765;
const WS_MAGIC = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

/** @type {Set<import('node:net').Socket>} */
const clients = new Set();
const recentMessages = [];
let simSpeed = 0.18;
let simPhase = 0;

function encodeWsTextFrame(text) {
  const payload = Buffer.from(text, 'utf8');
  const len = payload.length;
  let header;
  if (len < 126) {
    header = Buffer.alloc(2);
    header[0] = 0x81;
    header[1] = len;
  } else if (len < 65536) {
    header = Buffer.alloc(4);
    header[0] = 0x81;
    header[1] = 126;
    header.writeUInt16BE(len, 2);
  } else {
    header = Buffer.alloc(10);
    header[0] = 0x81;
    header[1] = 127;
    header.writeBigUInt64BE(BigInt(len), 2);
  }
  return Buffer.concat([header, payload]);
}

function decodeWsFrames(buffer) {
  const messages = [];
  let offset = 0;
  while (offset + 2 <= buffer.length) {
    const b0 = buffer[offset];
    const b1 = buffer[offset + 1];
    const opcode = b0 & 0x0f;
    const masked = (b1 & 0x80) !== 0;
    let payloadLen = b1 & 0x7f;
    let pos = offset + 2;

    if (payloadLen === 126) {
      if (pos + 2 > buffer.length) break;
      payloadLen = buffer.readUInt16BE(pos);
      pos += 2;
    } else if (payloadLen === 127) {
      if (pos + 8 > buffer.length) break;
      payloadLen = Number(buffer.readBigUInt64BE(pos));
      pos += 8;
    }

    const maskOffset = pos;
    if (masked) pos += 4;
    if (pos + payloadLen > buffer.length) break;

    const data = Buffer.alloc(payloadLen);
    if (masked) {
      for (let i = 0; i < payloadLen; i++) {
        data[i] = buffer[pos + i] ^ buffer[maskOffset + (i % 4)];
      }
    } else {
      buffer.copy(data, 0, pos, pos + payloadLen);
    }

    if (opcode === 0x8) {
      messages.push({ close: true });
    } else if (opcode === 0x1) {
      messages.push({ text: data.toString('utf8') });
    }
    offset = pos + payloadLen;
  }
  return { messages, remaining: buffer.subarray(offset) };
}

const server = http.createServer((req, res) => {
  if (req.url === '/status') {
    res.writeHead(200, { 'Content-Type': 'application/json' });
    res.end(
      JSON.stringify({
        status: 'active',
        wsUrl: `ws://localhost:${PORT}`,
        clients: clients.size,
        recentMessages: recentMessages.slice(-10),
      }),
    );
    return;
  }

  res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
  res.end(`<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <title>Hermes Agent WebSocket</title>
  <style>
    body { margin: 0; padding: 24px; background: #F2EEE6; color: #22252A; font-family: 'IBM Plex Sans', system-ui, sans-serif; }
    .card { max-width: 680px; background: #EAE4D9; border: 1px solid #CFC8BA; border-radius: 4px; padding: 16px; }
    .mono { font-family: 'IBM Plex Mono', ui-monospace, monospace; font-size: 13px; }
    .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; background: #D9501E; margin-right: 6px; }
    pre { background: #F2EEE6; border: 1px solid #CFC8BA; padding: 10px; overflow: auto; font-size: 12px; }
  </style>
</head>
<body>
  <div class="card">
    <h2 style="margin-top:0;"><span class="dot"></span>Hermes Agent WebSocket</h2>
    <p class="mono">WebSocket endpoint: <strong>ws://localhost:${PORT}</strong></p>
    <p class="mono" id="clients">Connected clients: ${clients.size}</p>
    <p>Channels: <code>joint_states</code> (50 Hz out), <code>cmd_vel</code>, <code>gait_params</code>, <code>arm_target</code></p>
    <pre id="log" class="mono">Waiting for WebSocket frames...</pre>
  </div>
  <script>
    const ws = new WebSocket('ws://' + location.host);
    ws.onopen = () => ws.send(JSON.stringify({ type: 'subscribe', channel: 'joint_states' }));
    ws.onmessage = (e) => {
      document.getElementById('log').textContent = e.data;
    };
    setInterval(async () => {
      const r = await fetch('/status').then(x => x.json());
      document.getElementById('clients').textContent = 'Connected clients: ' + r.clients;
    }, 1000);
  </script>
</body>
</html>`);
});

server.on('upgrade', (req, socket) => {
  const key = req.headers['sec-websocket-key'];
  if (!key) {
    socket.destroy();
    return;
  }
  const accept = crypto
    .createHash('sha1')
    .update(key + WS_MAGIC)
    .digest('base64');

  socket.write(
    [
      'HTTP/1.1 101 Switching Protocols',
      'Upgrade: websocket',
      'Connection: Upgrade',
      `Sec-WebSocket-Accept: ${accept}`,
      '',
      '',
    ].join('\r\n'),
  );

  clients.add(socket);
  let rxBuf = Buffer.alloc(0);

  socket.on('data', (chunk) => {
    rxBuf = Buffer.concat([rxBuf, chunk]);
    const { messages, remaining } = decodeWsFrames(rxBuf);
    rxBuf = remaining;
    for (const msg of messages) {
      if (msg.close) {
        socket.end();
        clients.delete(socket);
        return;
      }
      if (msg.text) {
        recentMessages.push(msg.text);
        if (recentMessages.length > 20) recentMessages.shift();
        try {
          const parsed = JSON.parse(msg.text);
          if (parsed.type === 'cmd_vel' && typeof parsed.payload?.linearX === 'number') {
            simSpeed = parsed.payload.linearX;
          }
        } catch {
          // ignore malformed JSON
        }
      }
    }
  });

  socket.on('close', () => clients.delete(socket));
  socket.on('error', () => clients.delete(socket));
});

// Stream 50 Hz joint_states to all connected Hermes clients
setInterval(() => {
  if (clients.size === 0) return;
  simPhase = (simPhase + 0.02 * Math.max(0.2, simSpeed * 4)) % (Math.PI * 2);
  const s = Math.sin(simPhase);
  const c = Math.cos(simPhase);
  const frame = encodeWsTextFrame(
    JSON.stringify({
      type: 'joint_states',
      channel: 'joint_states',
      payload: {
        name: [
          'fl_coxa_joint', 'fl_femur_joint', 'fl_tibia_joint',
          'fr_coxa_joint', 'fr_femur_joint', 'fr_tibia_joint',
          'ml_coxa_joint', 'ml_femur_joint', 'ml_tibia_joint',
          'mr_coxa_joint', 'mr_femur_joint', 'mr_tibia_joint',
          'rl_coxa_joint', 'rl_femur_joint', 'rl_tibia_joint',
          'rr_coxa_joint', 'rr_femur_joint', 'rr_tibia_joint',
          'base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch', 'wrist_roll', 'wrist_yaw',
        ],
        position: [
          0.25 * s, 0.25 + 0.15 * c, -0.85,
          -0.25 * s, 0.25 - 0.15 * c, -0.85,
          -0.25 * s, 0.25 - 0.15 * c, -0.85,
          0.25 * s, 0.25 + 0.15 * c, -0.85,
          0.25 * s, 0.25 + 0.15 * c, -0.85,
          -0.25 * s, 0.25 - 0.15 * c, -0.85,
          0.5 * s, 0.25 + 0.2 * c, 0.85 + 0.2 * s, 0.2, 0.0, 0.0,
        ],
        velocity: [],
        effort: [],
      },
    }),
  );

  for (const client of clients) {
    if (!client.destroyed) {
      client.write(frame);
    }
  }
}, 20);

server.listen(PORT, '0.0.0.0', () => {
  console.log(`Hermes Agent WebSocket active at ws://localhost:${PORT} (inspector: http://localhost:${PORT})`);
});
