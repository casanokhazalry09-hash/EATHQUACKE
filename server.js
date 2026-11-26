const express = require('express');
const cors = require('cors');
const Database = require('better-sqlite3');

const app = express();
app.use(cors());
app.use(express.json());
app.use(express.static('client/dist'));

const db = new Database('quake.db');
db.exec(`
CREATE TABLE IF NOT EXISTS events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  device_id TEXT, peak_g REAL, duration_ms INTEGER,
  severity TEXT, time TEXT, created_at TEXT DEFAULT CURRENT_TIMESTAMP
);
CREATE TABLE IF NOT EXISTS heartbeat (device_id TEXT PRIMARY KEY, last_seen TEXT);
`);
for (const col of ['dominant_hz REAL', 's_wave_ms INTEGER']) {
  try { db.exec(`ALTER TABLE events ADD COLUMN ${col}`); } catch (e) { /* column already exists */ }
}

app.post('/api/events', (req, res) => {
  const { device_id, peak_g, duration_ms, severity, time, dominant_hz, s_wave_ms } = req.body;
  db.prepare(`INSERT INTO events (device_id, peak_g, duration_ms, severity, time, dominant_hz, s_wave_ms)
              VALUES (?,?,?,?,?,?,?)`)
    .run(device_id, peak_g, duration_ms, severity, time || new Date().toISOString(),
         dominant_hz ?? null, s_wave_ms ?? null);
  res.json({ ok: true });
});

app.post('/api/heartbeat', (req, res) => {
  db.prepare('INSERT OR REPLACE INTO heartbeat VALUES (?, ?)')
    .run(req.body.device_id, new Date().toISOString());
  res.json({ ok: true });
});

app.get('/api/events', (req, res) => {
  res.json(db.prepare('SELECT * FROM events ORDER BY id DESC LIMIT 200').all());
});

app.get('/api/status', (req, res) => {
  const last = db.prepare('SELECT * FROM events ORDER BY id DESC LIMIT 1').get();
  const hb = db.prepare('SELECT * FROM heartbeat ORDER BY last_seen DESC LIMIT 1').get();
  const online = hb && (Date.now() - new Date(hb.last_seen).getTime()) < 90000;
  const recent = last && last.severity === 'strong' &&
    (Date.now() - new Date(last.created_at + 'Z').getTime()) < 15000;
  res.json({ online: !!online, last_seen: hb?.last_seen, alert: !!recent, last_event: last });
});

app.get('/api/export.csv', (req, res) => {
  const rows = db.prepare('SELECT * FROM events ORDER BY id DESC').all();
  const csv = 'id,device_id,peak_g,dominant_hz,s_wave_ms,duration_ms,severity,time\n' +
    rows.map(r => [r.id, r.device_id, r.peak_g, r.dominant_hz, r.s_wave_ms, r.duration_ms, r.severity, r.time].join(',')).join('\n');
  res.type('text/csv').send(csv);
});

const PORT = 3000;

app.listen(PORT, "0.0.0.0", () => {
  console.log(`QUAKEGUARD 360 running on port ${PORT}`);
  console.log(`ESP32 server: http://192.168.1.104:${PORT}`);
});