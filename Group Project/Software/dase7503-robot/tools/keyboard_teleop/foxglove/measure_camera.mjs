#!/usr/bin/env node
// Read-only camera measurements. Node >= 22; no npm packages required.
import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { writeFileSync } from 'node:fs';
import { parseArgs } from 'node:util';

const { values: args } = parseArgs({ options: {
  url: { type: 'string', default: 'ws://10.12.194.1:8765' },
  topic: { type: 'string', default: '/camera/image_raw/compressed' },
  seconds: { type: 'string', default: '20' },
  ssh: { type: 'string' },
  identity: { type: 'string' },
  output: { type: 'string' },
  frame: { type: 'string' },
} });
const seconds = Number(args.seconds);
if (!Number.isFinite(seconds) || seconds < 3 || seconds > 300) {
  throw new Error('--seconds must be between 3 and 300');
}
const nowMs = () => performance.timeOrigin + performance.now();

// Estimate Pi clock minus Mac clock over one SSH session. The Pi clock may be
// hours behind when offline; subtracting its stamp from Date.now() is invalid.
async function clockSample() {
  if (!args.ssh) return undefined;
  const command = "python3 -u -c 'import sys,time; print(\"ready\"); " +
    "[(print(time.time_ns())) for line in sys.stdin]'";
  const sshArgs = ['-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
    '-o', 'ConnectTimeout=5'];
  if (args.identity) sshArgs.push('-o', 'IdentitiesOnly=yes', '-i', args.identity);
  const child = spawn('ssh', [...sshArgs, args.ssh, command],
    { stdio: ['pipe', 'pipe', 'inherit'] });
  const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]();
  let timer;
  try {
    return await Promise.race([
      (async () => {
        if ((await lines.next()).value !== 'ready') throw new Error('SSH clock probe failed');
        const samples = [];
        for (let i = 0; i < 7; i++) {
          const start = nowMs();
          child.stdin.write('ping\n');
          const line = await lines.next();
          const end = nowMs();
          if (line.done || !/^\d+$/.test(line.value)) throw new Error('Invalid clock reply');
          samples.push({ rtt_ms: end - start,
            offset_ms: Number(BigInt(line.value)) / 1e6 - (start + end) / 2 });
        }
        samples.sort((a, b) => a.rtt_ms - b.rtt_ms);
        return samples[0];
      })(),
      new Promise((_, reject) => { timer = setTimeout(
        () => reject(new Error('SSH clock probe timed out')), 10000); }),
      new Promise((_, reject) => child.once('error', reject)),
    ]);
  } finally {
    clearTimeout(timer);
    child.stdin.end();
    child.kill();
  }
}

function compressedImage(payload) {
  if (payload.length < 20 || payload[0] !== 0 || ![0, 1].includes(payload[1])) {
    throw new Error('Expected CDR sensor_msgs/CompressedImage');
  }
  const little = payload[1] === 1;
  let cursor = 4;
  function u32(signed = false) {
    cursor = 4 + Math.ceil((cursor - 4) / 4) * 4;
    const method = `read${signed ? 'Int' : 'UInt'}32${little ? 'LE' : 'BE'}`;
    const value = payload[method](cursor);
    cursor += 4;
    return value;
  }
  function string() {
    const length = u32();
    if (!length || cursor + length > payload.length) throw new Error('Invalid CDR string');
    const result = payload.toString('utf8', cursor, cursor + length - 1);
    cursor += length;
    return result;
  }
  const stamp = u32(true) * 1000 + u32() / 1e6;
  const frame_id = string();
  const format = string();
  const length = u32();
  if (cursor + length > payload.length) throw new Error('Incomplete image');
  return { stamp, frame_id, format, jpeg: payload.subarray(cursor, cursor + length) };
}

function stats(values) {
  if (!values.length) return null;
  const sorted = [...values].sort((a, b) => a - b);
  return { min: sorted[0], p50: sorted[Math.floor(sorted.length * 0.5)],
    p95: sorted[Math.min(sorted.length - 1, Math.floor(sorted.length * 0.95))],
    max: sorted.at(-1) };
}

const clock = await clockSample();
const samples = [];
let lastImage, channelId, firstArrival, measureTimer, failure, server, protocol;
let completed = false;
const ws = new WebSocket(args.url, ['foxglove.sdk.v1', 'foxglove.websocket.v1']);
ws.binaryType = 'arraybuffer';
await new Promise((resolve) => {
  const deadline = setTimeout(() => {
    failure = new Error('No complete camera measurement before timeout');
    ws.close(); resolve();
  }, (seconds + 15) * 1000);
  ws.onopen = () => { protocol = ws.protocol; };
  ws.onerror = (event) => {
    if (!completed) failure = event.error ?? new Error('WebSocket connection failed');
  };
  ws.onmessage = (event) => {
    try {
      if (typeof event.data === 'string') {
        const msg = JSON.parse(event.data);
        if (msg.op === 'serverInfo') server = msg.metadata;
        if (msg.op === 'advertise' && channelId === undefined) {
          const channel = msg.channels.find((c) => c.topic === args.topic);
          if (channel) {
            if (channel.encoding !== 'cdr' || !/sensor_msgs\/(msg\/)?CompressedImage$/.test(channel.schemaName)) {
              throw new Error('Topic must be a CDR sensor_msgs/CompressedImage');
            }
            channelId = channel.id;
            ws.send(JSON.stringify({ op: 'subscribe', subscriptions: [{ id: 1, channelId }] }));
          }
        }
        if (msg.op === 'status' && msg.level === 2) throw new Error(msg.message);
        return;
      }
      const packet = Buffer.from(event.data);
      if (packet[0] !== 1 || packet.readUInt32LE(1) !== 1) return;
      const arrival = nowMs();
      firstArrival ??= arrival;
      if (!measureTimer) measureTimer = setTimeout(() => {
        completed = true;
        ws.close();
      }, (seconds + 2) * 1000);
      // Exclude discovery, connection setup and the first two seconds of frames.
      if (arrival - firstArrival < 2000) return;
      const image = compressedImage(packet.subarray(13));
      const bridge = Number(packet.readBigUInt64LE(5)) / 1e6;
      samples.push({ arrival_ms: arrival, stamp_ms: image.stamp, bytes: packet.length,
        camera_to_bridge_ms: bridge - image.stamp,
        camera_to_mac_ms: clock ? arrival + clock.offset_ms - image.stamp : undefined });
      lastImage = image;
    } catch (error) { failure = error; ws.close(); }
  };
  ws.onclose = () => { clearTimeout(deadline); clearTimeout(measureTimer); resolve(); };
});
if (failure) throw failure;
if (!completed) throw new Error('Camera connection closed before the measurement finished');
if (samples.length < 2) throw new Error(`No usable frames on ${args.topic}`);
const elapsed = samples.at(-1).arrival_ms - samples[0].arrival_ms;
const totalBytes = samples.slice(1).reduce((sum, row) => sum + row.bytes, 0);
const result = {
  measured_at: new Date().toISOString(), url: args.url, topic: args.topic,
  protocol, server, clock, count: samples.length, duration_s: elapsed / 1000,
  fps: (samples.length - 1) * 1000 / elapsed, mbps: totalBytes * 8 / elapsed / 1000,
  frame_bytes: stats(samples.map((s) => s.bytes)),
  camera_to_bridge_ms: stats(samples.map((s) => s.camera_to_bridge_ms)),
  camera_to_mac_ms: clock ? stats(samples.map((s) => s.camera_to_mac_ms)) : null,
  arrival_gap_ms: stats(samples.slice(1).map((s, i) => s.arrival_ms - samples[i].arrival_ms)),
  note: 'Arrival latency excludes Foxglove rendering; SSH clock estimate uncertainty is at least half its RTT.',
};
console.log(JSON.stringify(result, null, 2));
if (args.output) writeFileSync(args.output, JSON.stringify({ ...result, samples }, null, 2) + '\n');
if (args.frame) {
  if (!/jpeg|jpg/i.test(lastImage.format)) throw new Error('Frame is not JPEG');
  writeFileSync(args.frame, lastImage.jpeg);
}
