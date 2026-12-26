(function () {
  window.NeonSurvivor = window.NeonSurvivor || {};

  class WeaponSystem {
    constructor(game) {
      this.game = game;
      this.reset();
    }

    reset() {
      this.levels = {
        pulse: 1,
        orbit: 0,
        lightning: 0,
        nova: 0,
        missile: 0,
        aura: 0,
        boomerang: 0,
        frost: 0,
        railgun: 0,
        drone: 0,
      };
      this.timers = {
        pulse: 0.15,
        lightning: 0.5,
        nova: 1.0,
        missile: 0.8,
        aura: 0.15,
        boomerang: 0.7,
        frost: 0.6,
        railgun: 1.1,
      };
      this.orbitAngle = 0;
      this.projectiles = [];
      this.missiles = [];
      this.boomerangs = [];
      this.frostShards = [];
      this.railBeams = [];
      this.drones = [];
      this.droneBolts = [];
      this.lightningArcs = [];
      this.shockwaves = [];
      this.delayedNovas = [];
      this.auraPulse = 0;
    }

    getLevel(id) {
      return this.levels[id] || 0;
    }

    upgrade(id) {
      const cfg = window.NeonSurvivor.CONFIG.WEAPONS[id];
      if (!cfg) return;
      this.levels[id] = Math.min(cfg.maxLevel, (this.levels[id] || 0) + 1);
      if (id === 'drone') {
        this.syncDroneCount();
      }
    }

    syncDroneCount() {
      const lvl = this.levels.drone;
      if (lvl <= 0) return;
      const spec = window.NeonSurvivor.CONFIG.WEAPONS.drone.levels[lvl - 1];
      while (this.drones.length < spec.drones) {
        const ang = (Math.PI * 2 * this.drones.length) / Math.max(1, spec.drones);
        this.drones.push({
          x: this.game.player.x + Math.cos(ang) * 55,
          y: this.game.player.y + Math.sin(ang) * 55,
          angle: ang,
          fireTimer: Math.random() * 0.25,
        });
      }
    }

    rollDamage(baseDamage) {
      const p = this.game.player;
      const isCrit = Math.random() < p.critChance;
      const dmg = Math.round(baseDamage * p.damageMult * (isCrit ? p.critMult : 1));
      return { dmg, isCrit };
    }

    update(dt) {
      const { player, enemies, audio } = this.game;
      const cdr = player.cooldownMult;
      const rangeMult = player.visionRangeMult || 1;
      const WEAPONS = window.NeonSurvivor.CONFIG.WEAPONS;

      // 1. Pulse Laser
      if (this.levels.pulse > 0) {
        const spec = WEAPONS.pulse.levels[this.levels.pulse - 1];
        this.timers.pulse -= dt;
        if (this.timers.pulse <= 0) {
          const aimAngle = this.getAimAngle(580 * rangeMult);
          if (aimAngle !== null) {
            this.timers.pulse = spec.cooldown * cdr;
            const count = spec.count;
            for (let i = 0; i < count; i++) {
              const offset = (i - (count - 1) / 2) * spec.spread;
              const ang = aimAngle + offset;
              this.projectiles.push({
                x: player.x + Math.cos(ang) * 18,
                y: player.y + Math.sin(ang) * 18,
                vx: Math.cos(ang) * spec.speed,
                vy: Math.sin(ang) * spec.speed,
                angle: ang,
                radius: 5,
                damage: spec.damage,
                pierce: spec.pierce,
                hitIds: new Set(),
                life: 1.15 * rangeMult,
                color: WEAPONS.pulse.color,
              });
            }
            audio.playLaser();
          } else {
            this.timers.pulse = 0.08;
          }
        }
      }

      // 2. Orbiting Blades
      if (this.levels.orbit > 0) {
        const spec = WEAPONS.orbit.levels[this.levels.orbit - 1];
        this.orbitAngle += spec.speed * dt;
        const blades = spec.blades;
        for (let b = 0; b < blades; b++) {
          const a = this.orbitAngle + (b * Math.PI * 2) / blades;
          const bx = player.x + Math.cos(a) * spec.radius;
          const by = player.y + Math.sin(a) * spec.radius;

          for (let i = enemies.length - 1; i >= 0; i--) {
            const e = enemies[i];
            if (e.orbitHitCooldown > 0) continue;
            const radSum = spec.bladeRadius + e.radius;
            const dx = e.x - bx;
            const dy = e.y - by;
            if (dx * dx + dy * dy <= radSum * radSum) {
              e.orbitHitCooldown = 0.2;
              const { dmg, isCrit } = this.rollDamage(spec.damage);
              const kbAng = Math.atan2(e.y - player.y, e.x - player.x);
              this.game.damageEnemy(e, dmg, isCrit, Math.cos(kbAng) * 120, Math.sin(kbAng) * 120, WEAPONS.orbit.color);
            }
          }
        }
      }

      // 3. Chain Lightning (multi-strike at high levels!)
      if (this.levels.lightning > 0) {
        const spec = WEAPONS.lightning.levels[this.levels.lightning - 1];
        this.timers.lightning -= dt;
        if (this.timers.lightning <= 0 && enemies.length > 0) {
          const candidates = this.findNearestEnemies(player.x, player.y, spec.range * rangeMult, spec.strikes);
          if (candidates.length > 0) {
            this.timers.lightning = spec.cooldown * cdr;
            candidates.forEach((target) => this.fireLightning(target, spec));
            audio.playLightning();
          } else {
            this.timers.lightning = 0.12;
          }
        }
      }

      // 4. Nova Shockwave (double echo wave at Lv.5+)
      if (this.levels.nova > 0) {
        const spec = WEAPONS.nova.levels[this.levels.nova - 1];
        this.timers.nova -= dt;
        if (this.timers.nova <= 0) {
          this.timers.nova = spec.cooldown * cdr;
          this.triggerNovaWave(spec, 1.0);
          if (spec.doubleWave) {
            this.delayedNovas.push({ timer: 0.24, spec });
          }
        }
      }
      for (let i = this.delayedNovas.length - 1; i >= 0; i--) {
        this.delayedNovas[i].timer -= dt;
        if (this.delayedNovas[i].timer <= 0) {
          this.triggerNovaWave(this.delayedNovas[i].spec, 0.65);
          this.delayedNovas.splice(i, 1);
        }
      }

      // 5. Homing Missiles (Emerald Plasma)
      if (this.levels.missile > 0) {
        const spec = WEAPONS.missile.levels[this.levels.missile - 1];
        this.timers.missile -= dt;
        if (this.timers.missile <= 0 && enemies.length > 0) {
          this.timers.missile = spec.cooldown * cdr;
          for (let i = 0; i < spec.count; i++) {
            const spreadAng = (Math.PI * 2 * i) / spec.count + Math.random() * 0.4;
            this.missiles.push({
              x: player.x,
              y: player.y,
              vx: Math.cos(spreadAng) * spec.speed * 0.6,
              vy: Math.sin(spreadAng) * spec.speed * 0.6,
              speed: spec.speed,
              damage: spec.damage,
              blastRadius: spec.blastRadius,
              life: 2.8,
              trailTimer: 0,
            });
          }
          audio.playMissile();
        }
      }

      // 6. EMP Aura
      if (this.levels.aura > 0) {
        const spec = WEAPONS.aura.levels[this.levels.aura - 1];
        this.auraPulse += dt * 4.2;
        this.timers.aura -= dt;
        if (this.timers.aura <= 0) {
          this.timers.aura = spec.tick * Math.max(0.62, cdr);
          const rSq = spec.radius * spec.radius;
          for (let i = enemies.length - 1; i >= 0; i--) {
            const e = enemies[i];
            const dx = e.x - player.x;
            const dy = e.y - player.y;
            if (dx * dx + dy * dy <= rSq + e.radius * e.radius) {
              e.applySlow(spec.slow, spec.tick + 0.18);
              const { dmg, isCrit } = this.rollDamage(spec.damage);
              this.game.damageEnemy(e, dmg, isCrit, 0, 0, WEAPONS.aura.color, true);
            }
          }
        }
      }

      // 7. Boomerang Phase Chakram
      if (this.levels.boomerang > 0) {
        const spec = WEAPONS.boomerang.levels[this.levels.boomerang - 1];
        this.timers.boomerang -= dt;
        if (this.timers.boomerang <= 0 && enemies.length > 0) {
          const baseAng = this.getAimAngle(620 * rangeMult);
          if (baseAng !== null) {
            this.timers.boomerang = spec.cooldown * cdr;
            for (let i = 0; i < spec.count; i++) {
              const ang = baseAng + (i * Math.PI * 2) / spec.count;
              this.boomerangs.push({
                x: player.x,
                y: player.y,
                vx: Math.cos(ang) * spec.speed,
                vy: Math.sin(ang) * spec.speed,
                speed: spec.speed,
                size: spec.size,
                damage: spec.damage,
                returning: false,
                travelled: 0,
                maxDist: spec.maxDist * rangeMult,
                spin: 0,
                hitMap: new Map(),
                life: 3.8,
              });
            }
            audio.playDash();
          } else {
            this.timers.boomerang = 0.12;
          }
        }
      }

      // 8. Cryo Frost Shards
      if (this.levels.frost > 0) {
        const spec = WEAPONS.frost.levels[this.levels.frost - 1];
        this.timers.frost -= dt;
        if (this.timers.frost <= 0 && enemies.length > 0) {
          const baseAng = this.getAimAngle(520 * rangeMult);
          if (baseAng !== null) {
            this.timers.frost = spec.cooldown * cdr;
            const totalFan = Math.min(Math.PI * 1.15, 0.17 * (spec.count - 1));
            for (let i = 0; i < spec.count; i++) {
              const frac = spec.count === 1 ? 0 : i / (spec.count - 1) - 0.5;
              const ang = baseAng + frac * totalFan;
              this.frostShards.push({
                x: player.x + Math.cos(ang) * 16,
                y: player.y + Math.sin(ang) * 16,
                vx: Math.cos(ang) * 620,
                vy: Math.sin(ang) * 620,
                angle: ang,
                radius: 6,
                damage: spec.damage,
                pierce: spec.pierce,
                slow: spec.slow,
                slowDur: spec.slowDur,
                shatter: spec.shatter,
                isSplinter: false,
                hitIds: new Set(),
                life: 1.0 * rangeMult,
              });
            }
            audio.playFrost();
          } else {
            this.timers.frost = 0.12;
          }
        }
      }

      // 9. Annihilation Railgun
      if (this.levels.railgun > 0) {
        const spec = WEAPONS.railgun.levels[this.levels.railgun - 1];
        this.timers.railgun -= dt;
        if (this.timers.railgun <= 0 && enemies.length > 0) {
          const targets = this.pickRailgunTargets(spec.range * rangeMult, spec.beams);
          if (targets.length > 0) {
            this.timers.railgun = spec.cooldown * cdr;
            targets.forEach((t) => this.fireRailBeam(t, { ...spec, range: spec.range * rangeMult }));
            this.game.addShake(5.5);
            audio.playRailgun();
          } else {
            this.timers.railgun = 0.15;
          }
        }
      }

      // 10. Autonomous Sentinel Drones
      if (this.levels.drone > 0) {
        this.updateDrones(dt, WEAPONS.drone.levels[this.levels.drone - 1], cdr, rangeMult);
      }

      this.updateProjectiles(dt);
      this.updateMissiles(dt);
      this.updateBoomerangs(dt);
      this.updateFrostShards(dt);
      this.updateDroneBolts(dt);
      this.updateVisualFX(dt);
    }

    triggerNovaWave(spec, mult) {
      const { player, enemies, audio } = this.game;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.nova.color;
      this.shockwaves.push({
        x: player.x,
        y: player.y,
        radius: 14,
        maxRadius: spec.radius * (mult < 1 ? 1.08 : 1),
        color,
        life: 0.34,
        maxLife: 0.34,
      });
      this.game.addShake(4.5 * mult);
      audio.playNova();

      const rad = spec.radius * (mult < 1 ? 1.08 : 1);
      const rSq = rad * rad;
      for (let i = enemies.length - 1; i >= 0; i--) {
        const e = enemies[i];
        const dx = e.x - player.x;
        const dy = e.y - player.y;
        const dSq = dx * dx + dy * dy;
        if (dSq <= rSq) {
          const d = Math.sqrt(dSq) || 1;
          const { dmg, isCrit } = this.rollDamage(spec.damage * mult);
          this.game.damageEnemy(e, dmg, isCrit, (dx / d) * spec.knockback * mult, (dy / d) * spec.knockback * mult, color);
        }
      }
    }

    getAimAngle(maxRange) {
      const { player, mouse, aimMode } = this.game;
      if (aimMode === 'manual') {
        return Math.atan2(mouse.worldY - player.y, mouse.worldX - player.x);
      }
      const target = this.game.findNearestEnemy(player.x, player.y, maxRange);
      if (!target) return null;
      return Math.atan2(target.y - player.y, target.x - player.x);
    }

    findNearestEnemies(x, y, maxRange, limit) {
      const maxSq = maxRange * maxRange;
      const list = [];
      for (let i = 0; i < this.game.enemies.length; i++) {
        const e = this.game.enemies[i];
        if (e.hp <= 0) continue;
        const dx = e.x - x;
        const dy = e.y - y;
        const dSq = dx * dx + dy * dy;
        if (dSq <= maxSq) list.push({ e, dSq });
      }
      list.sort((a, b) => a.dSq - b.dSq);
      return list.slice(0, limit).map((item) => item.e);
    }

    pickRailgunTargets(range, count) {
      const { player, enemies } = this.game;
      const rSq = range * range;
      const candidates = [];
      for (let i = 0; i < enemies.length; i++) {
        const e = enemies[i];
        if (e.hp <= 0) continue;
        const dx = e.x - player.x;
        const dy = e.y - player.y;
        const dSq = dx * dx + dy * dy;
        if (dSq <= rSq) {
          // Prioritize Bosses & Elites, then high HP targets
          const priority = (e.isBoss ? 1e7 : e.isElite ? 1e5 : 0) + e.hp - Math.sqrt(dSq) * 0.2;
          candidates.push({ e, priority });
        }
      }
      candidates.sort((a, b) => b.priority - a.priority);
      return candidates.slice(0, count).map((c) => c.e);
    }

    fireRailBeam(target, spec) {
      const { player, enemies } = this.game;
      const ang = Math.atan2(target.y - player.y, target.x - player.x);
      const bx = Math.cos(ang);
      const by = Math.sin(ang);
      const x1 = player.x + bx * 14;
      const y1 = player.y + by * 14;
      const x2 = x1 + bx * spec.range;
      const y2 = y1 + by * spec.range;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.railgun.color;

      this.railBeams.push({
        x1,
        y1,
        x2,
        y2,
        width: spec.width,
        color,
        life: 0.26,
        maxLife: 0.26,
      });

      const halfW = spec.width * 0.65;
      for (let i = enemies.length - 1; i >= 0; i--) {
        const e = enemies[i];
        const px = e.x - x1;
        const py = e.y - y1;
        const proj = px * bx + py * by;
        if (proj >= -e.radius && proj <= spec.range + e.radius) {
          const perp = Math.abs(px * -by + py * bx);
          if (perp <= halfW + e.radius) {
            const { dmg, isCrit } = this.rollDamage(spec.damage);
            this.game.damageEnemy(e, dmg, isCrit, bx * 140, by * 140, color);
          }
        }
      }
    }

    fireLightning(firstTarget, spec) {
      const hitSet = new Set();
      let current = firstTarget;
      const points = [{ x: this.game.player.x, y: this.game.player.y }];
      const color = window.NeonSurvivor.CONFIG.WEAPONS.lightning.color;

      for (let hop = 0; hop < spec.chains && current; hop++) {
        hitSet.add(current.id);
        points.push({ x: current.x, y: current.y });
        const { dmg, isCrit } = this.rollDamage(spec.damage * Math.max(0.55, 1 - hop * 0.035));
        this.game.damageEnemy(current, dmg, isCrit, 0, 0, color);

        let next = null;
        let bestDistSq = spec.jumpRange * spec.jumpRange;
        for (let i = 0; i < this.game.enemies.length; i++) {
          const cand = this.game.enemies[i];
          if (cand.hp <= 0 || hitSet.has(cand.id)) continue;
          const dx = cand.x - current.x;
          const dy = cand.y - current.y;
          const dSq = dx * dx + dy * dy;
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            next = cand;
          }
        }
        current = next;
      }

      this.lightningArcs.push({ points, life: 0.22, maxLife: 0.22 });
    }

    updateDrones(dt, spec, cdr, rangeMult = 1) {
      const { player } = this.game;
      this.syncDroneCount();
      const count = this.drones.length;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.drone.color;

      for (let i = 0; i < count; i++) {
        const d = this.drones[i];
        d.angle += dt * 1.45;
        const slotAng = d.angle + (i * Math.PI * 2) / count;
        const desiredX = player.x + Math.cos(slotAng) * 78;
        const desiredY = player.y + Math.sin(slotAng) * 78;
        d.x += (desiredX - d.x) * Math.min(1, 7.5 * dt);
        d.y += (desiredY - d.y) * Math.min(1, 7.5 * dt);

        d.fireTimer -= dt;
        if (d.fireTimer <= 0) {
          const target = this.game.findNearestEnemy(d.x, d.y, spec.range * rangeMult);
          if (target) {
            d.fireTimer = spec.fireRate * cdr;
            const ang = Math.atan2(target.y - d.y, target.x - d.x);
            const shots = spec.twin ? [-0.07, 0.07] : [0];
            shots.forEach((off) => {
              const a = ang + off;
              this.droneBolts.push({
                x: d.x,
                y: d.y,
                vx: Math.cos(a) * spec.speed,
                vy: Math.sin(a) * spec.speed,
                angle: a,
                damage: spec.damage,
                life: 0.85,
                color,
              });
            });
          } else {
            d.fireTimer = 0.1;
          }
        }
      }
    }

    updateDroneBolts(dt) {
      const enemies = this.game.enemies;
      for (let i = this.droneBolts.length - 1; i >= 0; i--) {
        const b = this.droneBolts[i];
        b.x += b.vx * dt;
        b.y += b.vy * dt;
        b.life -= dt;
        let hit = b.life <= 0;
        if (!hit) {
          for (let j = enemies.length - 1; j >= 0; j--) {
            const e = enemies[j];
            const r = e.radius + 4;
            const dx = e.x - b.x;
            const dy = e.y - b.y;
            if (dx * dx + dy * dy <= r * r) {
              const { dmg, isCrit } = this.rollDamage(b.damage);
              this.game.damageEnemy(e, dmg, isCrit, 0, 0, b.color, true);
              hit = true;
              break;
            }
          }
        }
        if (hit) this.droneBolts.splice(i, 1);
      }
    }

    updateBoomerangs(dt) {
      const { player, enemies } = this.game;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.boomerang.color;

      for (let i = this.boomerangs.length - 1; i >= 0; i--) {
        const bm = this.boomerangs[i];
        bm.life -= dt;
        bm.spin += dt * 16;

        if (!bm.returning) {
          const step = Math.hypot(bm.vx, bm.vy) * dt;
          bm.x += bm.vx * dt;
          bm.y += bm.vy * dt;
          bm.travelled += step;
          if (bm.travelled >= bm.maxDist) {
            bm.returning = true;
            bm.hitMap.clear(); // Allow slicing every enemy a second time on return!
          }
        } else {
          const dx = player.x - bm.x;
          const dy = player.y - bm.y;
          const d = Math.hypot(dx, dy) || 1;
          const retSpeed = bm.speed * 1.25;
          bm.vx = (dx / d) * retSpeed;
          bm.vy = (dy / d) * retSpeed;
          bm.x += bm.vx * dt;
          bm.y += bm.vy * dt;
          if (d < player.radius + bm.size) {
            this.boomerangs.splice(i, 1);
            continue;
          }
        }

        // Hit enemies along path
        for (let j = enemies.length - 1; j >= 0; j--) {
          const e = enemies[j];
          const prevHit = bm.hitMap.get(e.id) || 0;
          if (prevHit > 0) continue;
          const r = bm.size + e.radius;
          const dx = e.x - bm.x;
          const dy = e.y - bm.y;
          if (dx * dx + dy * dy <= r * r) {
            bm.hitMap.set(e.id, 1);
            const { dmg, isCrit } = this.rollDamage(bm.damage);
            this.game.damageEnemy(e, dmg, isCrit, bm.vx * 0.12, bm.vy * 0.12, color);
          }
        }

        if (bm.life <= 0) this.boomerangs.splice(i, 1);
      }
    }

    updateFrostShards(dt) {
      const enemies = this.game.enemies;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.frost.color;

      for (let i = this.frostShards.length - 1; i >= 0; i--) {
        const s = this.frostShards[i];
        s.x += s.vx * dt;
        s.y += s.vy * dt;
        s.life -= dt;

        let destroyed = s.life <= 0;
        if (!destroyed) {
          for (let j = enemies.length - 1; j >= 0; j--) {
            const e = enemies[j];
            if (s.hitIds.has(e.id)) continue;
            const r = s.radius + e.radius;
            const dx = e.x - s.x;
            const dy = e.y - s.y;
            if (dx * dx + dy * dy <= r * r) {
              s.hitIds.add(e.id);
              e.applySlow(s.slow, s.slowDur);
              const { dmg, isCrit } = this.rollDamage(s.damage);
              this.game.damageEnemy(e, dmg, isCrit, s.vx * 0.08, s.vy * 0.08, color);

              // Shatter into mini ice splinters on high levels
              if (!s.isSplinter && s.shatter > 0) {
                for (let k = 0; k < s.shatter; k++) {
                  const a = Math.random() * Math.PI * 2;
                  this.frostShards.push({
                    x: s.x,
                    y: s.y,
                    vx: Math.cos(a) * 440,
                    vy: Math.sin(a) * 440,
                    angle: a,
                    radius: 4,
                    damage: Math.round(s.damage * 0.48),
                    pierce: 1,
                    slow: s.slow * 0.7,
                    slowDur: s.slowDur * 0.6,
                    shatter: 0,
                    isSplinter: true,
                    hitIds: new Set([e.id]),
                    life: 0.36,
                  });
                }
              }

              s.pierce--;
              if (s.pierce <= 0) {
                destroyed = true;
                break;
              }
            }
          }
        }

        if (destroyed) this.frostShards.splice(i, 1);
      }
    }

    updateProjectiles(dt) {
      const enemies = this.game.enemies;
      for (let i = this.projectiles.length - 1; i >= 0; i--) {
        const p = this.projectiles[i];
        p.x += p.vx * dt;
        p.y += p.vy * dt;
        p.life -= dt;

        let destroyed = p.life <= 0;
        if (!destroyed) {
          for (let j = enemies.length - 1; j >= 0; j--) {
            const e = enemies[j];
            if (p.hitIds.has(e.id)) continue;
            const r = p.radius + e.radius;
            const dx = e.x - p.x;
            const dy = e.y - p.y;
            if (dx * dx + dy * dy <= r * r) {
              p.hitIds.add(e.id);
              const { dmg, isCrit } = this.rollDamage(p.damage);
              const speedLen = Math.hypot(p.vx, p.vy) || 1;
              this.game.damageEnemy(e, dmg, isCrit, (p.vx / speedLen) * 90, (p.vy / speedLen) * 90, p.color);
              p.pierce--;
              if (p.pierce <= 0) {
                destroyed = true;
                break;
              }
            }
          }
        }

        if (destroyed) this.projectiles.splice(i, 1);
      }
    }

    updateMissiles(dt) {
      const enemies = this.game.enemies;
      const color = window.NeonSurvivor.CONFIG.WEAPONS.missile.color;
      for (let i = this.missiles.length - 1; i >= 0; i--) {
        const m = this.missiles[i];
        m.life -= dt;
        m.trailTimer -= dt;

        const target = this.game.findNearestEnemy(m.x, m.y, 680);
        if (target) {
          const desired = Math.atan2(target.y - m.y, target.x - m.x);
          const current = Math.atan2(m.vy, m.vx);
          let diff = desired - current;
          while (diff > Math.PI) diff -= Math.PI * 2;
          while (diff < -Math.PI) diff += Math.PI * 2;
          const turn = Math.max(-7.8 * dt, Math.min(7.8 * dt, diff));
          const nextAng = current + turn;
          m.vx = Math.cos(nextAng) * m.speed;
          m.vy = Math.sin(nextAng) * m.speed;
        }

        m.x += m.vx * dt;
        m.y += m.vy * dt;

        if (m.trailTimer <= 0) {
          m.trailTimer = 0.032;
          this.game.spawnParticle(m.x, m.y, color, 4, 0.2, -m.vx * 0.12, -m.vy * 0.12);
        }

        let exploded = m.life <= 0;
        if (!exploded) {
          for (let j = 0; j < enemies.length; j++) {
            const e = enemies[j];
            const r = e.radius + 9;
            const dx = e.x - m.x;
            const dy = e.y - m.y;
            if (dx * dx + dy * dy <= r * r) {
              exploded = true;
              break;
            }
          }
        }

        if (exploded) {
          this.detonateMissile(m, color);
          this.missiles.splice(i, 1);
        }
      }
    }

    detonateMissile(m, color) {
      this.game.audio.playExplosion();
      this.shockwaves.push({
        x: m.x,
        y: m.y,
        radius: 8,
        maxRadius: m.blastRadius,
        color,
        life: 0.24,
        maxLife: 0.24,
      });
      for (let k = 0; k < 10; k++) {
        const a = Math.random() * Math.PI * 2;
        const spd = 60 + Math.random() * 140;
        this.game.spawnParticle(m.x, m.y, k % 2 ? color : '#00f0ff', 4.8, 0.28, Math.cos(a) * spd, Math.sin(a) * spd);
      }

      const rSq = m.blastRadius * m.blastRadius;
      for (let i = this.game.enemies.length - 1; i >= 0; i--) {
        const e = this.game.enemies[i];
        const dx = e.x - m.x;
        const dy = e.y - m.y;
        const dSq = dx * dx + dy * dy;
        if (dSq <= rSq + e.radius * e.radius) {
          const d = Math.sqrt(dSq) || 1;
          const { dmg, isCrit } = this.rollDamage(m.damage);
          this.game.damageEnemy(e, dmg, isCrit, (dx / d) * 140, (dy / d) * 140, color);
        }
      }
    }

    updateVisualFX(dt) {
      for (let i = this.lightningArcs.length - 1; i >= 0; i--) {
        this.lightningArcs[i].life -= dt;
        if (this.lightningArcs[i].life <= 0) this.lightningArcs.splice(i, 1);
      }
      for (let i = this.railBeams.length - 1; i >= 0; i--) {
        this.railBeams[i].life -= dt;
        if (this.railBeams[i].life <= 0) this.railBeams.splice(i, 1);
      }
      for (let i = this.shockwaves.length - 1; i >= 0; i--) {
        const s = this.shockwaves[i];
        s.life -= dt;
        const t = 1 - Math.max(0, s.life / s.maxLife);
        s.radius = s.maxRadius * (1 - Math.pow(1 - t, 3));
        if (s.life <= 0) this.shockwaves.splice(i, 1);
      }
    }

    drawUnderPlayer(ctx) {
      const { player } = this.game;
      const WEAPONS = window.NeonSurvivor.CONFIG.WEAPONS;

      if (this.levels.aura > 0) {
        const spec = WEAPONS.aura.levels[this.levels.aura - 1];
        const pulse = 0.5 + 0.5 * Math.sin(this.auraPulse);
        ctx.save();
        const grad = ctx.createRadialGradient(player.x, player.y, spec.radius * 0.1, player.x, player.y, spec.radius);
        grad.addColorStop(0, 'rgba(0, 255, 166, 0.03)');
        grad.addColorStop(0.75, `rgba(0, 255, 166, ${0.09 + pulse * 0.05})`);
        grad.addColorStop(1, `rgba(0, 255, 166, ${0.26 + pulse * 0.14})`);
        ctx.fillStyle = grad;
        ctx.beginPath();
        ctx.arc(player.x, player.y, spec.radius, 0, Math.PI * 2);
        ctx.fill();

        ctx.strokeStyle = `rgba(0, 255, 166, ${0.42 + pulse * 0.25})`;
        ctx.lineWidth = 2;
        ctx.setLineDash([8, 6]);
        ctx.beginPath();
        ctx.arc(player.x, player.y, spec.radius, this.auraPulse * 0.3, this.auraPulse * 0.3 + Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }
    }

    drawOverEntities(ctx) {
      const { player } = this.game;
      const WEAPONS = window.NeonSurvivor.CONFIG.WEAPONS;

      // Shockwaves (Allied Ice-Blue / Emerald)
      for (let i = 0; i < this.shockwaves.length; i++) {
        const s = this.shockwaves[i];
        const alpha = Math.max(0, s.life / s.maxLife);
        ctx.save();
        ctx.strokeStyle = s.color;
        ctx.globalAlpha = alpha * 0.88;
        ctx.lineWidth = 4 + alpha * 6;
        ctx.shadowColor = s.color;
        ctx.shadowBlur = 16;
        ctx.beginPath();
        ctx.arc(s.x, s.y, s.radius, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }

      // Railgun Beams
      for (let i = 0; i < this.railBeams.length; i++) {
        const rb = this.railBeams[i];
        const alpha = Math.max(0, rb.life / rb.maxLife);
        ctx.save();
        ctx.lineCap = 'round';
        ctx.globalAlpha = alpha;
        ctx.shadowColor = rb.color;
        ctx.shadowBlur = 22;
        ctx.strokeStyle = rb.color;
        ctx.lineWidth = rb.width * alpha;
        ctx.beginPath();
        ctx.moveTo(rb.x1, rb.y1);
        ctx.lineTo(rb.x2, rb.y2);
        ctx.stroke();

        ctx.shadowBlur = 0;
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = Math.max(2, rb.width * 0.36 * alpha);
        ctx.beginPath();
        ctx.moveTo(rb.x1, rb.y1);
        ctx.lineTo(rb.x2, rb.y2);
        ctx.stroke();
        ctx.restore();
      }

      // Orbiting Blades (Neon Violet/Magenta)
      if (this.levels.orbit > 0) {
        const spec = WEAPONS.orbit.levels[this.levels.orbit - 1];
        const color = WEAPONS.orbit.color;
        ctx.save();
        ctx.strokeStyle = 'rgba(224, 64, 251, 0.18)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(player.x, player.y, spec.radius, 0, Math.PI * 2);
        ctx.stroke();

        ctx.shadowColor = color;
        ctx.shadowBlur = 14;
        for (let b = 0; b < spec.blades; b++) {
          const a = this.orbitAngle + (b * Math.PI * 2) / spec.blades;
          const bx = player.x + Math.cos(a) * spec.radius;
          const by = player.y + Math.sin(a) * spec.radius;
          ctx.save();
          ctx.translate(bx, by);
          ctx.rotate(this.orbitAngle * 3.5 + b);
          ctx.fillStyle = color;
          ctx.beginPath();
          for (let k = 0; k < 4; k++) {
            const ka = (k * Math.PI) / 2;
            ctx.lineTo(Math.cos(ka) * spec.bladeRadius, Math.sin(ka) * spec.bladeRadius);
            ctx.lineTo(Math.cos(ka + Math.PI / 4) * (spec.bladeRadius * 0.42), Math.sin(ka + Math.PI / 4) * (spec.bladeRadius * 0.42));
          }
          ctx.closePath();
          ctx.fill();
          ctx.fillStyle = '#ffffff';
          ctx.beginPath();
          ctx.arc(0, 0, 3.2, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        }
        ctx.restore();
      }

      // Autonomous Drones & Drone Bolts
      if (this.drones.length > 0) {
        const dColor = WEAPONS.drone.color;
        ctx.save();
        for (let i = 0; i < this.drones.length; i++) {
          const d = this.drones[i];
          ctx.shadowColor = dColor;
          ctx.shadowBlur = 10;
          ctx.fillStyle = dColor;
          ctx.beginPath();
          ctx.arc(d.x, d.y, 7.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.shadowBlur = 0;
          ctx.fillStyle = '#061524';
          ctx.beginPath();
          ctx.arc(d.x, d.y, 3.6, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.lineCap = 'round';
        for (let i = 0; i < this.droneBolts.length; i++) {
          const b = this.droneBolts[i];
          ctx.strokeStyle = b.color;
          ctx.lineWidth = 3;
          ctx.beginPath();
          ctx.moveTo(b.x - Math.cos(b.angle) * 11, b.y - Math.sin(b.angle) * 11);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
        }
        ctx.restore();
      }

      // Boomerang Phase Chakrams
      if (this.boomerangs.length > 0) {
        const bColor = WEAPONS.boomerang.color;
        ctx.save();
        for (let i = 0; i < this.boomerangs.length; i++) {
          const bm = this.boomerangs[i];
          ctx.save();
          ctx.translate(bm.x, bm.y);
          ctx.rotate(bm.spin);
          ctx.shadowColor = bColor;
          ctx.shadowBlur = 14;
          ctx.strokeStyle = bColor;
          ctx.lineWidth = 4;
          ctx.beginPath();
          ctx.arc(0, 0, bm.size * 0.78, 0, Math.PI * 1.65);
          ctx.stroke();
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.arc(0, 0, bm.size * 0.55, Math.PI * 0.25, Math.PI * 1.45);
          ctx.stroke();
          ctx.restore();
        }
        ctx.restore();
      }

      // Frost Shards
      if (this.frostShards.length > 0) {
        const fColor = WEAPONS.frost.color;
        ctx.save();
        for (let i = 0; i < this.frostShards.length; i++) {
          const s = this.frostShards[i];
          ctx.save();
          ctx.translate(s.x, s.y);
          ctx.rotate(s.angle);
          ctx.shadowColor = fColor;
          ctx.shadowBlur = 10;
          ctx.fillStyle = fColor;
          const len = s.isSplinter ? 8 : 13;
          const wid = s.isSplinter ? 3 : 4.5;
          ctx.beginPath();
          ctx.moveTo(len, 0);
          ctx.lineTo(0, -wid);
          ctx.lineTo(-len * 0.6, 0);
          ctx.lineTo(0, wid);
          ctx.closePath();
          ctx.fill();
          ctx.restore();
        }
        ctx.restore();
      }

      // Pulse Laser Projectiles
      ctx.save();
      ctx.lineCap = 'round';
      for (let i = 0; i < this.projectiles.length; i++) {
        const p = this.projectiles[i];
        const tailX = p.x - Math.cos(p.angle) * 20;
        const tailY = p.y - Math.sin(p.angle) * 20;
        ctx.shadowColor = p.color;
        ctx.shadowBlur = 12;
        ctx.strokeStyle = p.color;
        ctx.lineWidth = 5;
        ctx.beginPath();
        ctx.moveTo(tailX, tailY);
        ctx.lineTo(p.x, p.y);
        ctx.stroke();

        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(tailX + (p.x - tailX) * 0.35, tailY + (p.y - tailY) * 0.35);
        ctx.lineTo(p.x, p.y);
        ctx.stroke();
      }
      ctx.restore();

      // Homing Missiles (Emerald Plasma)
      const mColor = WEAPONS.missile.color;
      ctx.save();
      for (let i = 0; i < this.missiles.length; i++) {
        const m = this.missiles[i];
        const ang = Math.atan2(m.vy, m.vx);
        ctx.save();
        ctx.translate(m.x, m.y);
        ctx.rotate(ang);
        ctx.shadowColor = mColor;
        ctx.shadowBlur = 10;
        ctx.fillStyle = mColor;
        ctx.beginPath();
        ctx.moveTo(11, 0);
        ctx.lineTo(-7, -5);
        ctx.lineTo(-4, 0);
        ctx.lineTo(-7, 5);
        ctx.closePath();
        ctx.fill();
        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(2, 0, 2.2, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
      ctx.restore();

      // Chain Lightning Arcs
      const lColor = WEAPONS.lightning.color;
      for (let i = 0; i < this.lightningArcs.length; i++) {
        const arc = this.lightningArcs[i];
        const alpha = Math.max(0, arc.life / arc.maxLife);
        ctx.save();
        ctx.globalAlpha = alpha;
        ctx.strokeStyle = lColor;
        ctx.shadowColor = lColor;
        ctx.shadowBlur = 16;
        ctx.lineWidth = 4;
        this.strokeJaggedChain(ctx, arc.points);

        ctx.strokeStyle = '#ffffff';
        ctx.shadowBlur = 0;
        ctx.lineWidth = 1.6;
        this.strokeJaggedChain(ctx, arc.points);
        ctx.restore();
      }
    }

    strokeJaggedChain(ctx, pts) {
      if (pts.length < 2) return;
      ctx.beginPath();
      ctx.moveTo(pts[0].x, pts[0].y);
      for (let i = 1; i < pts.length; i++) {
        const a = pts[i - 1];
        const b = pts[i];
        const midX = (a.x + b.x) * 0.5 + (Math.random() - 0.5) * 18;
        const midY = (a.y + b.y) * 0.5 + (Math.random() - 0.5) * 18;
        ctx.lineTo(midX, midY);
        ctx.lineTo(b.x, b.y);
      }
      ctx.stroke();
    }
  }

  window.NeonSurvivor.WeaponSystem = WeaponSystem;
})();
