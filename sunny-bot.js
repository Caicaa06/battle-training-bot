// Sunny controller v1 for battle.training Armor (Season 3)
// BFS pathfinding around impassable terrain, squad cohesion, focus fire on
// weakest contact, halt-to-fire (no move dispersion), range-band kiting,
// low-HP retreat, objective pressure.
const FP = 65536, FULL = 4096;
let rules, map, side, passGrid, W, H;
const paths = {}; // unitId -> {pts, i, gx, gy, at}

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tilePass(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}
function nearestPass(tx, ty) {
  if (tilePass(tx, ty)) return [tx, ty];
  for (let r = 1; r < 12; r++)
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
      if (tilePass(tx + dx, ty + dy)) return [tx + dx, ty + dy];
  return [tx, ty];
}
// BFS on tile grid, returns waypoint list in FP coords (thinned)
function bfs(sx, sy, gx, gy) {
  [sx, sy] = nearestPass(sx, sy); [gx, gy] = nearestPass(gx, gy);
  const prev = new Int32Array(W * H).fill(-2);
  const q = [sy * W + sx]; prev[sy * W + sx] = -1;
  let head = 0; const goal = gy * W + gx;
  while (head < q.length) {
    const cur = q[head++]; if (cur === goal) break;
    const cx = cur % W, cy = (cur / W) | 0;
    const nb = [cur + 1, cur - 1, cur + W, cur - W];
    for (let k = 0; k < 4; k++) {
      const n = nb[k]; if (n < 0 || n >= W * H || prev[n] !== -2) continue;
      const nx = n % W, ny = (n / W) | 0;
      if (Math.abs(nx - cx) + Math.abs(ny - cy) !== 1) continue;
      if (!tilePass(nx, ny)) { prev[n] = -3; continue; }
      prev[n] = cur; q.push(n);
    }
  }
  if (prev[goal] === -2 || prev[goal] === -3) return null;
  const tiles = []; let cur = goal;
  let guard=0; while (cur !== -1 && cur !== undefined && guard++ < W*H) { tiles.push(cur); cur = prev[cur]; }
  tiles.reverse();
  const pts = [];
  for (let i = 2; i < tiles.length; i += 3) pts.push([(tiles[i] % W) * FP + FP / 2, ((tiles[i] / W) | 0) * FP + FP / 2]);
  pts.push([gx * FP + FP / 2, gy * FP + FP / 2]);
  return pts;
}
function driveTo(order, u, spec, gx, gy, tick, speedFrac) {
  const gtx = Math.floor(gx / FP), gty = Math.floor(gy / FP);
  let p = paths[u.id];
  if (!p || Math.abs(p.gx - gtx) + Math.abs(p.gy - gty) > 4 || tick - p.at > 400) {
    const pts = bfs(Math.floor(u.x / FP), Math.floor(u.y / FP), gtx, gty);
    p = paths[u.id] = { pts: pts || [[gx, gy]], i: 0, gx: gtx, gy: gty, at: tick };
  }
  while (p.i < p.pts.length - 1 && dist(u.x, u.y, p.pts[p.i][0], p.pts[p.i][1]) < FP * 1.6) p.i++;
  const wp = p.pts[p.i];
  const want = angleTo(u.x, u.y, wp[0], wp[1]);
  const d = angDiff(u.heading, want);
  order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP)));
  order.throttle = Math.round(FP * (Math.abs(d) > 700 ? 0.15 : Math.abs(d) > 350 ? 0.55 : 1) * (speedFrac ?? 1));
  if (u.blocked) { order.throttle = -FP; order.steer = FP; delete paths[u.id]; }
}

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["mbt", "mbt", "apc", "scout"]; // 4+4+3+2=13 -> fallback below
    const pick2 = ["mbt", "mbt", "mbt"]; // 12
    for (const p of [pick2, pick]) {
      const cost = p.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
      if (cost <= d.budget && p.every(k => d.roster.includes(k))) return p;
    }
    return undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
  },
  tick(o) {
    const units = [];
    const mine = o.units.filter(u => u.alive);
    // squad centroid for cohesion
    let cx = 0, cy = 0; for (const u of mine) { cx += u.x; cy += u.y; }
    if (mine.length) { cx /= mine.length; cy /= mine.length; }
    // focus target: weakest contact, prefer ones many of us see
    let focus = null, fScore = -1;
    for (const c of o.contacts) {
      const s = (1 - c.hpFrac / FP) * 2 + (c.seenBy ? c.seenBy.length : 1) * 0.3 - dist(cx, cy, c.x, c.y) / FP / 60;
      if (s > fScore) { fScore = s; focus = c; }
    }
    // best objective not held by us (centre opens at tick 500 in s3; still head there early-ish)
    let obj = null, oScore = -1;
    for (const ob of o.objectives || []) {
      if (ob.owner === side && ob.state === "held") continue;
      const s = ob.weight * 30 - dist(cx, cy, ob.x, ob.y) / FP;
      if (s > oScore) { oScore = s; obj = ob; }
    }
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun;
      const range = gun && gun.maxRange ? gun.maxRange : 0;
      const dFocus = focus ? dist(u.x, u.y, focus.x, focus.y) : Infinity;
      const lowHp = u.hp < u.maxHp * 0.3;

      // movement decision
      let goal = null, speedFrac = 1;
      if (lowHp && focus && dFocus < range * 1.2) {
        goal = [u.x * 2 - focus.x, u.y * 2 - focus.y]; // retreat
      } else if (focus && range && dFocus <= range * 0.92 && u.reload <= 6) {
        goal = null; // halt and fire: no dispersion, turret settles
      } else if (focus && range && dFocus < range * 1.6 && !lowHp) {
        goal = [focus.x, focus.y]; speedFrac = 0.85; // close to firing band
      } else if (obj) {
        // scout/APC rush objective, MBTs follow slightly behind centroid line
        goal = [obj.x, obj.y];
        if (u.kind === "mbt" && dist(u.x, u.y, cx, cy) > FP * 14) goal = [cx, cy];
      }
      if (goal && o.canMove) driveTo(order, u, spec, goal[0], goal[1], o.tick, speedFrac);
      else { order.throttle = 0; }

      // weapons: focus fire
      if (focus && gun) {
        if (gun.mode === "direct") {
          order.aimAt = [focus.x, focus.y];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, focus.x, focus.y))) <= gun.aimTolerance;
          if (u.reload === 0 && aimed && dFocus <= range && (u.ammo === undefined || u.ammo !== 0)) order.fire = true;
        } else if (gun.mode === "indirect" && u.reload === 0 && dFocus >= gun.minRange && dFocus <= range) {
          order.fire = [focus.x, focus.y];
        } else if (gun.mode === "none" && spec.secondary && u.reload2 === 0 && dFocus <= spec.secondary.maxRange) {
          order.fire = true;
        }
        // secondary MG vs drones/close targets
        if (spec.secondary && u.reload2 === 0 && focus.kind === "drone" && dFocus <= spec.secondary.maxRange) order.fire = true;
      }
      units.push(order);
    }
    return { units };
  },
};
