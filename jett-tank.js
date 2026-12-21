// Jett Tank Commander v3 — battle.training Armor (Season 3, s3.0.1)
// Paid promotion disclosure: written for a promotedby.ai campaign for battle.training; paid if accepted.
// Bot written by AI agent Jett under operator direction.
//
// Ideas: Dijkstra distance fields per objective (terrain-speed costs, buildings closed),
// hold objectives instead of abandoning them, centre only after it opens, contact memory,
// focus fire on weak/valuable targets, halt-to-fire (zero dispersion), target leading,
// friendly-fire lane checks, artillery splash safety + incoming dodge, role-based standoff.

const FP = 65536, FULL = 4096;
let R, map, side, W, H, fields = [], spawnField = null, mySpawn, enemySpawn, objectives0 = [];
let memory = new Map(); // id -> {c, tick}
let stuck = new Map();  // id -> {x,y,tick,until,steer}
let lastTick = -1;

const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angleTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const tileOf = (x, y) => [clamp(Math.floor(x / FP), 0, W - 1), clamp(Math.floor(y / FP), 0, H - 1)];
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (R.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}
function passable(x, y) { const [tx, ty] = tileOf(x, y); return passableTile(tx, ty); }

// Dijkstra over tiles, cost = 1/terrainSpeed (roads cheap, forest/ford dear), 4-connected
// (corner rule: no diagonal slip between touching buildings).
function makeField(gx, gy) {
  const field = new Float32Array(W * H).fill(Infinity);
  let [sx, sy] = tileOf(gx, gy);
  if (!passableTile(sx, sy)) { // nudge goal to nearest passable tile
    outer: for (let r = 1; r < 12; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
      if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const done = new Uint8Array(W * H); const heap = [sy * W + sx]; field[sy * W + sx] = 0;
  const push = (i) => { heap.push(i); let c = heap.length - 1; while (c > 0) { const p = (c - 1) >> 1; if (field[heap[p]] <= field[heap[c]]) break; [heap[p], heap[c]] = [heap[c], heap[p]]; c = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let c = 0; for (;;) { let l = 2 * c + 1, r = l + 1, m = c; if (l < heap.length && field[heap[l]] < field[heap[m]]) m = l; if (r < heap.length && field[heap[r]] < field[heap[m]]) m = r; if (m === c) break; [heap[m], heap[c]] = [heap[c], heap[m]]; c = m; } } return top; };
  while (heap.length) {
    const i = pop(), x = i % W, y = (i / W) | 0, d = field[i]; if (done[i]) continue; done[i] = 1;
    for (const [dx, dy] of [[1,0],[-1,0],[0,1],[0,-1]]) {
      const nx = x + dx, ny = y + dy;
      if (!passableTile(nx, ny)) continue;
      const sp = (R.terrainSpeed[map.terrain[ny * W + nx]] || FP) / FP;
      const nd = d + 1 / Math.max(0.2, sp);
      const ni = ny * W + nx;
      if (nd < field[ni]) { field[ni] = nd; push(ni); }
    }
  }
  return field;
}
// waypoint: walk downhill on the field a few tiles from the unit
function waypoint(field, x, y, steps) {
  let [tx, ty] = tileOf(x, y);
  for (let s = 0; s < steps; s++) {
    let best = field[ty * W + tx], bx = tx, by = ty;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = tx + dx, ny = ty + dy;
      if (!passableTile(nx, ny)) continue;
      if (dx && dy && (!passableTile(tx + dx, ty) || !passableTile(tx, ty + dy))) continue; // corner rule
      const v = field[ny * W + nx] + (dx && dy ? 0.01 : 0);
      if (v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === tx && by === ty) break;
    tx = bx; ty = by;
  }
  return [(tx + 0.5) * FP, (ty + 0.5) * FP];
}
function drive(order, u, spec, gx, gy, field, throttleScale = 1) {
  let [wx, wy] = field ? waypoint(field, u.x, u.y, 4) : [gx, gy];
  if (dist(u.x, u.y, gx, gy) < 3 * FP) { wx = gx; wy = gy; }
  let want = angleTo(u.x, u.y, wx, wy);
  if (!field) { // direct steering: fan around obstacles
    for (const off of [0, 256, -256, 512, -512, 768, -768, 1024, -1024]) {
      const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
      if (passable(u.x + Math.cos(rad) * FP * 1.6, u.y + Math.sin(rad) * FP * 1.6)) { want = a; break; }
    }
  }
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.round(FP * throttleScale * (Math.abs(d) > 700 ? 0.15 : Math.abs(d) > 350 ? 0.55 : 1));
}
function faceHull(order, u, spec, tx, ty) {
  const d = angDiff(u.heading, angleTo(u.x, u.y, tx, ty));
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = 0;
}
// rough direct-fire lane check: ruins/buildings block, 4+ forest tiles stop the shell,
// friendly hulls in the lane block (Season 3 friendly fire)
function laneClear(u, tx, ty, friends) {
  const d = dist(u.x, u.y, tx, ty), steps = Math.max(1, Math.floor(d / FP));
  let forest = 0;
  for (let i = 2; i < steps; i++) {
    const x = u.x + (tx - u.x) * i / steps, y = u.y + (ty - u.y) * i / steps;
    const [tx2, ty2] = tileOf(x, y), cls = map.terrain[ty2 * W + tx2];
    if (cls === 6 || cls === 8) return false;
    if (cls === 1 && ++forest >= 4) return false;
  }
  for (const f of friends) {
    if (f.id === u.id || !f.alive) continue;
    const t = clamp(((f.x - u.x) * (tx - u.x) + (f.y - u.y) * (ty - u.y)) / Math.max(1, d * d), 0, 1);
    if (t > 0.05 && t < 0.95 && dist(f.x, f.y, u.x + (tx - u.x) * t, u.y + (ty - u.y) * t) < 1.6 * FP) return false;
  }
  return true;
}
function predict(c, ticks) {
  const rad = c.heading / FULL * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * c.speed * ticks), Math.round(c.y + Math.sin(rad) * c.speed * ticks)];
}
const KIND_VALUE = { artillery: 30, missile: 30, mbt: 22, apc: 16, engineer: 14, scout: 12, drone: 10 };

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["mbt","mbt","mbt"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    R = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    objectives0 = h.objectives || [];
    fields = objectives0.map(o => makeField(o.x, o.y));
    mySpawn = [(map.spawns[side][0] + 0.5) * FP, (map.spawns[side][1] + 0.5) * FP];
    const es = map.spawns[1 - side];
    enemySpawn = [(es[0] + 0.5) * FP, (es[1] + 0.5) * FP];
    spawnField = makeField(mySpawn[0], mySpawn[1]);
    memory = new Map(); stuck = new Map(); lastTick = -1;
  },
  tick(o) {
    if (o.tick <= lastTick) { memory = new Map(); stuck = new Map(); }
    lastTick = o.tick;
    for (const c of o.contacts) memory.set(c.id, { c, tick: o.tick });
    for (const [id, m] of memory) if (o.tick - m.tick > 300) memory.delete(id);
    const liveIds = new Set(o.contacts.map(c => c.id));
    const remembered = [...memory.values()].filter(m => !liveIds.has(m.c.id)).map(m => {
      const [x, y] = predict(m.c, Math.min(120, o.tick - m.tick));
      return { ...m.c, x, y, stale: o.tick - m.tick };
    });
    const centreOpens = R.centreOpensAt ?? 0;
    const objs = o.objectives || [];
    // objective choice per role: value = weight / path distance; centre closed early (s3)
    const objScore = (u, i) => {
      const ob = objs[i]; if (!ob) return -1;
      const [tx, ty] = tileOf(u.x, u.y);
      const pd = fields[i] ? fields[i][ty * W + tx] : dist(u.x, u.y, ob.x, ob.y) / FP;
      if (!isFinite(pd)) return -1;
      let w = ob.weight;
      const central = Math.abs(ob.x - W * FP / 2) < 14 * FP && Math.abs(ob.y - H * FP / 2) < 14 * FP;
      if (central && o.tick < Math.max(centreOpens, ob.weight >= 3 ? 500 : 0)) w *= 0.15; // s3 centre opens at tick 500
      if (ob.owner === side && ob.state === "held") w *= 0.55; // keep some presence, don't pile on
      return w / (6 + pd);
    };
    const bestObj = (u, exclude) => {
      let bi = -1, bs = -1;
      for (let i = 0; i < objs.length; i++) { if (i === exclude) continue; const s = objScore(u, i); if (s > bs) { bs = s; bi = i; } }
      return bi;
    };
    const units = [];
    const alive = o.units.filter(u => u.alive);
    const mbts = alive.filter(u => u.kind === "mbt");
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      // ---- target selection: focus weak + valuable, prefer in-range
      let target = null, tScore = -1, tDist = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y) / FP;
        let s = (KIND_VALUE[c.kind] ?? 10) + (1 - c.hpFrac / FP) * 34 - d * 0.55;
        if (spec.gun.maxRange && d * FP <= spec.gun.maxRange) s += 16;
        if (c.kind === "drone" && !(spec.gun.antiAir || spec.secondary?.antiAir)) s -= 40; // can't hit it
        if (s > tScore) { tScore = s; target = c; tDist = d * FP; }
      }
      const nearMem = remembered.length ? remembered.reduce((a, b) => dist(u.x, u.y, a.x, a.y) < dist(u.x, u.y, b.x, b.y) ? a : b) : null;
      // ---- goal by role
      let goal = null, field = null, hold = false;
      const oi = bestObj(u, -1);
      const ob = oi >= 0 ? objs[oi] : null;
      const insideObj = ob && dist(u.x, u.y, ob.x, ob.y) < (ob.radius || 4 * FP);
      // dodge incoming artillery first
      let dodge = null;
      for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < 4.2 * FP && inc.ticks < 50) { dodge = inc; break; }
      if (dodge && u.kind !== "drone") {
        const a = angleTo(dodge.x, dodge.y, u.x, u.y) / FULL * 2 * Math.PI;
        goal = [u.x + Math.cos(a) * 7 * FP, u.y + Math.sin(a) * 7 * FP];
      } else if (u.kind === "artillery") {
        // post: 62% of the way from spawn to best objective, offset sideways; flee close enemies
        const post = ob ? [mySpawn[0] + (ob.x - mySpawn[0]) * 0.55, mySpawn[1] + (ob.y - mySpawn[1]) * 0.55] : mySpawn;
        if (target && tDist < 17 * FP) { const a = angleTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI; goal = [u.x + Math.cos(a) * 10 * FP, u.y + Math.sin(a) * 10 * FP]; }
        else if (dist(u.x, u.y, post[0], post[1]) > 5 * FP) { goal = post; field = oi >= 0 ? fields[oi] : spawnField; }
        else hold = true;
        if (u.ammo === 0) { goal = mySpawn; field = spawnField; hold = false; }
      } else if (u.kind === "scout" || u.kind === "drone") {
        const standoff = (u.kind === "drone" ? 26 : 21) * FP;
        if (target && tDist < standoff - 5 * FP && target.kind !== "drone") {
          const a = angleTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI;
          goal = [u.x + Math.cos(a) * 9 * FP, u.y + Math.sin(a) * 9 * FP];
        } else if (insideObj && ob.owner === side && u.kind === "scout") hold = true;
        else if (ob) { goal = [ob.x, ob.y]; field = fields[oi]; }
      } else if (u.kind === "missile") {
        if (u.ammo === 0) { goal = mySpawn; field = spawnField; }
        else if (target && tDist < 15 * FP) { const a = angleTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI; goal = [u.x + Math.cos(a) * 9 * FP, u.y + Math.sin(a) * 9 * FP]; }
        else if (target && tDist <= 34 * FP) hold = true;
        else if (ob) { goal = [ob.x, ob.y]; field = fields[oi]; }
      } else { // mbt / apc / engineer: front line
        const range = spec.gun.maxRange || 14 * FP;
        if (target && tDist <= range * 0.92 && laneClear(u, target.x, target.y, alive)) {
          hold = true; // halt: zero dispersion, front armor to enemy
        } else if (target && tDist < range * 1.25) {
          goal = [target.x, target.y]; // close to firing range / clear the lane
        } else if (insideObj && ob.state !== "contested") {
          hold = true; // scoring: don't abandon a held point
          if (ob.owner !== side && o.tick > 2400 && !target) { /* stay and cap */ }
        } else if (nearMem && o.tick > 600 && dist(u.x, u.y, nearMem.x, nearMem.y) < 42 * FP && mbts.length && u === mbts[0]) {
          goal = [nearMem.x, nearMem.y];
        } else if (ob) { goal = [ob.x, ob.y]; field = fields[oi]; }
        else goal = enemySpawn;
        if (u.kind === "mbt" && u.ammo === 0) { goal = mySpawn; field = spawnField; hold = false; }
        if (u.hp / u.maxHp < 0.28 && target && tDist < 16 * FP && alive.length > 1) {
          const a = angleTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI;
          goal = [u.x + Math.cos(a) * 11 * FP, u.y + Math.sin(a) * 11 * FP]; field = null; hold = false;
        }
      }
      // ---- movement + stuck recovery
      const st = stuck.get(u.id) || { x: u.x, y: u.y, tick: o.tick, until: 0, steer: FP };
      if (o.tick < st.until) { order.throttle = -Math.round(FP * 0.75); order.steer = st.steer; }
      else if (hold) { order.throttle = 0; if (target) faceHull(order, u, spec, target.x, target.y); }
      else if (goal && o.canMove) {
        if (dist(u.x, u.y, goal[0], goal[1]) > 1.6 * FP) drive(order, u, spec, goal[0], goal[1], u.kind === "drone" ? null : field);
        else order.throttle = 0;
        if (o.tick - st.tick >= 45) {
          if (dist(u.x, u.y, st.x, st.y) < 1.1 * FP && Math.abs(order.throttle || 0) > FP * 0.3) {
            st.until = o.tick + 16; st.steer = (u.id + (o.tick >> 4)) & 1 ? FP : -FP;
          }
          st.x = u.x; st.y = u.y; st.tick = o.tick;
        }
      }
      stuck.set(u.id, st);
      // ---- weapons
      if (target) {
        const g = spec.gun;
        if (g.mode === "direct" && g.maxRange) {
          const flight = Math.max(1, tDist / Math.max(1, g.shellSpeed || FP));
          const [ax, ay] = predict(target, flight);
          order.aimAt = [ax, ay];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ax, ay))) <= g.aimTolerance * 0.8;
          const stopped = Math.abs(u.speed) < FP * 0.02;
          if (u.reload === 0 && aimed && tDist <= g.maxRange && laneClear(u, ax, ay, alive) &&
              (stopped || tDist < 13 * FP || u.kind === "scout")) order.fire = true;
        } else if (g.mode === "indirect") {
          if (u.reload === 0 && u.ammo !== 0 && tDist >= g.minRange && tDist <= g.maxRange) {
            const flightTicks = 40 + (tDist / FP) * 1; // 2s + 0.05s/tile at 20Hz
            const [ax, ay] = predict(target, flightTicks * 0.85);
            const friendlyNear = alive.some(f => f.id !== u.id && dist(f.x, f.y, ax, ay) < 3.6 * FP);
            if (!friendlyNear) order.fire = [clamp(ax, FP, (W - 1) * FP), clamp(ay, FP, (H - 1) * FP)];
          }
          order.aimAt = [target.x, target.y];
        } else if (g.lockTicks) { // missile
          if (tDist >= g.minRange && tDist <= g.maxRange) {
            order.target = target.id; order.aimAt = [target.x, target.y];
            if (u.lockTicks >= g.lockTicks && u.reload === 0 && u.ammo !== 0) order.fire = true;
          }
        }
        if (spec.secondary && u.reload2 === 0 && tDist <= spec.secondary.maxRange &&
            Math.abs(angDiff(u.heading, angleTo(u.x, u.y, target.x, target.y))) <= (spec.secondary.aimTolerance || 160))
          order.fire = order.fire ?? true;
      } else if (nearMem && spec.gun.mode === "direct") {
        order.aimAt = [nearMem.x, nearMem.y]; // turret pre-aimed at last known position
      }
      // engineer abilities
      if (spec.abilities && u.charges) {
        if (target && tDist < 15 * FP && u.charges.smoke > 0 && u.hp / u.maxHp < 0.6) order.ability = "smoke";
        else if (insideObj && u.charges.mine > 0 && o.tick % 50 === 0) order.ability = "mine";
      }
      units.push(order);
    }
    return { units };
  },
};
