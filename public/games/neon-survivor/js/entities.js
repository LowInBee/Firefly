(function () {
  window.NeonSurvivor = window.NeonSurvivor || {};

  const MathUtil = {
    clamp(v, min, max) {
      return v < min ? min : v > max ? max : v;
    },
    rand(min, max) {
      return min + Math.random() * (max - min);
    },
    distSq(ax, ay, bx, by) {
      const dx = ax - bx;
      const dy = ay - by;
      return dx * dx + dy * dy;
    },
    dist(ax, ay, bx, by) {
      return Math.hypot(ax - bx, ay - by);
    },
    angle(ax, ay, bx, by) {
      return Math.atan2(by - ay, bx - ax);
    },
    lerp(a, b, t) {
      return a + (b - a) * t;
    },
  };

  function drawPolygon(ctx, x, y, radius, sides, rotation) {
    ctx.beginPath();
    for (let i = 0; i < sides; i++) {
      const a = rotation + (i * Math.PI * 2) / sides;
      const px = x + Math.cos(a) * radius;
      const py = y + Math.sin(a) * radius;
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.closePath();
  }

  class Enemy {
    constructor(typeKey, x, y, scaleHp, scaleDmg, scaleSpeed, isElite = false) {
      const cfg = window.NeonSurvivor.CONFIG.ENEMY_TYPES[typeKey];
      this.id = Enemy._nextId++;
      this.type = typeKey;
      this.name = cfg.name;
      this.subtitle = cfg.subtitle || '';
      this.x = x;
      this.y = y;
      this.vx = 0;
      this.vy = 0;
      this.kbx = 0;
      this.kby = 0;

      this.isBoss = !!cfg.isBoss;
      this.bossArchetype = cfg.bossArchetype || null;
      this.isElite = isElite && !this.isBoss;
      this.radius = cfg.radius * (this.isElite ? 1.32 : 1);
      this.maxHp = Math.round(cfg.hp * scaleHp * (this.isElite ? 2.8 : 1));
      this.hp = this.maxHp;
      this.speed = cfg.speed * scaleSpeed * (this.isElite ? 1.08 : 1);
      this.damage = Math.round(cfg.damage * scaleDmg * (this.isElite ? 1.35 : 1));
      this.xp = Math.round(cfg.xp * (this.isElite ? 4 : 1));
      this.score = Math.round(cfg.score * (this.isElite ? 3 : 1));
      this.color = this.isElite ? '#ffe600' : cfg.color;
      this.accentColor = cfg.accentColor || '#ffe600';
      this.shape = cfg.shape;

      this.ranged = !!cfg.ranged;
      this.shootRange = cfg.shootRange || 0;
      this.shootCooldown = cfg.shootCooldown || 2.2;
      this.shootTimer = MathUtil.rand(0.6, this.shootCooldown);
      this.splitsInto = cfg.splitsInto || 0;

      this.rotation = Math.random() * Math.PI * 2;
      this.hitFlash = 0;
      this.slowTimer = 0;
      this.slowFactor = 0;
      this.orbitHitCooldown = 0;
      this.shieldActive = false;

      // Boss state machine
      this.bossPhaseTimer = 2.0;
      this.bossState = 'chase';
      this.bossActionLabel = '追踪锁定';
      this.bossTargetAngle = 0;
      this.bossBurstLeft = 0;
      this.bossBeamAngle = 0;
      this.bossBeamActive = false;
      this.bossBeamWarning = false;
      this.bossBeamCount = 4;
      this.bossBeamLength = 420;
      this.bossBeamDir = 1;
      this.bossBlinkX = x;
      this.bossBlinkY = y;
      this.bossGravityActive = false;
      this.bossLastSkill = -1;
    }

    isEnraged() {
      return this.isBoss && this.hp / this.maxHp < 0.45;
    }

    applySlow(factor, duration) {
      const cap = this.isBoss ? factor * 0.45 : factor;
      this.slowFactor = Math.max(this.slowFactor, cap);
      this.slowTimer = Math.max(this.slowTimer, duration);
    }

    takeDamage(amount, kbX = 0, kbY = 0) {
      const finalDmg = this.shieldActive ? Math.max(1, Math.round(amount * 0.45)) : amount;
      this.hp -= finalDmg;
      this.hitFlash = 0.12;
      const kbResist = this.isBoss ? 0.06 : this.isElite ? 0.32 : 1.0;
      this.kbx += kbX * kbResist;
      this.kby += kbY * kbResist;
      return { killed: this.hp <= 0, actualDmg: finalDmg };
    }

    update(dt, player, game) {
      if (this.hitFlash > 0) this.hitFlash -= dt;
      if (this.orbitHitCooldown > 0) this.orbitHitCooldown -= dt;
      if (this.slowTimer > 0) {
        this.slowTimer -= dt;
        if (this.slowTimer <= 0) this.slowFactor = 0;
      }

      const dx = player.x - this.x;
      const dy = player.y - this.y;
      const d = Math.hypot(dx, dy) || 1;
      const dirX = dx / d;
      const dirY = dy / d;
      const effSpeed = this.speed * (1 - this.slowFactor);

      if (this.isBoss) {
        this.updateBoss(dt, player, game, dirX, dirY, d, effSpeed);
      } else if (this.ranged) {
        this.rotation += dt * 1.4;
        if (d > this.shootRange * 0.82) {
          this.vx = dirX * effSpeed;
          this.vy = dirY * effSpeed;
        } else if (d < this.shootRange * 0.45) {
          this.vx = -dirX * effSpeed * 0.65;
          this.vy = -dirY * effSpeed * 0.65;
        } else {
          this.vx = -dirY * effSpeed * 0.45;
          this.vy = dirX * effSpeed * 0.45;
        }

        this.shootTimer -= dt;
        if (this.shootTimer <= 0 && d < this.shootRange * 1.38) {
          this.shootTimer = this.shootCooldown;
          const ang = Math.atan2(dy, dx);
          const W = window.NeonSurvivor.CONFIG.WARNING_COLORS;
          game.spawnEnemyBullet(this.x, this.y, Math.cos(ang) * 265, Math.sin(ang) * 265, this.damage, W.RED, 6.5, { shape: 'needle' });
        }
      } else {
        this.vx = dirX * effSpeed;
        this.vy = dirY * effSpeed;
        if (this.shape === 'triangle') {
          this.rotation = Math.atan2(dy, dx);
        } else {
          this.rotation += dt * (this.type === 'brute' ? 0.7 : 2.1);
        }
      }

      this.x += (this.vx + this.kbx) * dt;
      this.y += (this.vy + this.kby) * dt;
      const decay = Math.exp(-9 * dt);
      this.kbx *= decay;
      this.kby *= decay;
    }

    pickNextSkill(count) {
      let idx = Math.floor(Math.random() * count);
      if (idx === this.bossLastSkill) idx = (idx + 1) % count;
      this.bossLastSkill = idx;
      return idx;
    }

    updateBoss(dt, player, game, dirX, dirY, d, effSpeed) {
      const enraged = this.isEnraged();
      const pace = enraged ? 1.24 : 1.0;
      const W = window.NeonSurvivor.CONFIG.WARNING_COLORS;

      this.rotation += dt * (enraged ? 1.7 : 1.1);
      this.bossPhaseTimer -= dt;
      this.shieldActive = false;
      this.bossBeamActive = false;
      this.bossBeamWarning = false;
      this.bossGravityActive = false;

      if (this.bossArchetype === 'overlord') {
        this.updateOverlord(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W);
      } else if (this.bossArchetype === 'seraph') {
        this.updateSeraph(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W);
      } else if (this.bossArchetype === 'matriarch') {
        this.updateMatriarch(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W);
      } else {
        this.updateSingularity(dt, player, game, dirX, dirY, d, effSpeed, enraged, pace, W);
      }
    }

    // Boss 1: OMEGA OVERLORD — Telegraphed Dash, Red/Yellow Barrage, Artillery Warning Zones
    updateOverlord(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W) {
      if (this.bossState === 'chase') {
        this.bossActionLabel = enraged ? '狂暴逼近' : '锁定追踪';
        this.vx = dirX * effSpeed * pace;
        this.vy = dirY * effSpeed * pace;
        if (this.bossPhaseTimer <= 0) {
          const skill = this.pickNextSkill(3);
          if (skill === 0) {
            this.bossState = 'charge';
            this.bossActionLabel = '⚠ 红线蓄力冲锋';
            this.bossPhaseTimer = enraged ? 0.62 : 0.78;
            this.bossTargetAngle = Math.atan2(player.y - this.y, player.x - this.x);
          } else if (skill === 1) {
            this.bossState = 'barrage';
            this.bossActionLabel = '⚠ 红黄交错弹幕';
            this.bossPhaseTimer = 1.8;
            this.bossBurstLeft = enraged ? 4 : 3;
            this.shootTimer = 0.05;
          } else {
            this.bossState = 'artillery';
            this.bossActionLabel = '⚠ 轨道警示轰炸';
            this.bossPhaseTimer = 1.25;
            const zoneCount = enraged ? 5 : 3;
            for (let i = 0; i < zoneCount; i++) {
              const ang = Math.random() * Math.PI * 2;
              const dist = i === 0 ? 0 : MathUtil.rand(70, 185);
              game.spawnHazardZone(
                player.x + Math.cos(ang) * dist,
                player.y + Math.sin(ang) * dist,
                enraged ? 78 : 68,
                1.05,
                Math.round(this.damage * 1.15),
                W.RED,
                { ringBullets: 6 }
              );
            }
            game.audio.playWarningBeep();
          }
        }
      } else if (this.bossState === 'charge') {
        this.vx = 0;
        this.vy = 0;
        this.bossTargetAngle = Math.atan2(player.y - this.y, player.x - this.x);
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'dash';
          this.bossActionLabel = '⚡ 极速冲锋';
          this.bossPhaseTimer = 0.6;
          game.audio.playNova();
        }
      } else if (this.bossState === 'dash') {
        const dashSpeed = effSpeed * (enraged ? 5.0 : 4.4);
        this.vx = Math.cos(this.bossTargetAngle) * dashSpeed;
        this.vy = Math.sin(this.bossTargetAngle) * dashSpeed;
        if (Math.random() < 0.6) {
          game.spawnParticle(this.x, this.y, W.RED, 14, 0.24, 0, 0);
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.8 : 2.3;
          const count = enraged ? 16 : 12;
          for (let i = 0; i < count; i++) {
            const a = (i * Math.PI * 2) / count + this.rotation;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 245, Math.sin(a) * 245, Math.round(this.damage * 0.72), W.RED, 7);
          }
        }
      } else if (this.bossState === 'barrage') {
        this.vx = dirX * effSpeed * 0.42;
        this.vy = dirY * effSpeed * 0.42;
        this.shootTimer -= dt;
        if (this.shootTimer <= 0 && this.bossBurstLeft > 0) {
          this.bossBurstLeft--;
          this.shootTimer = enraged ? 0.38 : 0.48;
          const count = enraged ? 16 : 13;
          const offset = this.bossBurstLeft * 0.24;
          const color = this.bossBurstLeft % 2 === 0 ? W.YELLOW : W.RED;
          for (let i = 0; i < count; i++) {
            const a = (i * Math.PI * 2) / count + offset;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 225, Math.sin(a) * 225, Math.round(this.damage * 0.7), color, 6.8);
          }
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.7 : 2.2;
        }
      } else if (this.bossState === 'artillery') {
        this.vx = dirX * effSpeed * 0.55;
        this.vy = dirY * effSpeed * 0.55;
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.7 : 2.2;
        }
      }
    }

    // Boss 2: SOLAR SERAPH — Sweeping Cross Beams, Golden Spiral, Blink Ambush
    updateSeraph(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W) {
      if (this.bossState === 'chase') {
        this.bossActionLabel = enraged ? '炽阳狂暴' : '光翼巡航';
        this.vx = dirX * effSpeed * pace;
        this.vy = dirY * effSpeed * pace;
        if (this.bossPhaseTimer <= 0) {
          const skill = this.pickNextSkill(3);
          if (skill === 0) {
            this.bossState = 'beam_charge';
            this.bossActionLabel = '⚠ 激光射线预警';
            this.bossPhaseTimer = 0.9;
            this.bossBeamAngle = Math.atan2(player.y - this.y, player.x - this.x) + Math.PI / 4;
            this.bossBeamCount = enraged ? 6 : 4;
            this.bossBeamDir = Math.random() < 0.5 ? 1 : -1;
            game.audio.playWarningBeep();
          } else if (skill === 1) {
            this.bossState = 'spiral';
            this.bossActionLabel = '⚠ 黄金螺旋弹幕';
            this.bossPhaseTimer = 2.4;
            this.shootTimer = 0.05;
          } else {
            this.bossState = 'blink_charge';
            this.bossActionLabel = '⚠ 相位瞬移预警';
            this.bossPhaseTimer = 0.85;
            const ang = Math.random() * Math.PI * 2;
            const dist = 200;
            this.bossBlinkX = player.x + Math.cos(ang) * dist;
            this.bossBlinkY = player.y + Math.sin(ang) * dist;
            game.spawnHazardZone(this.bossBlinkX, this.bossBlinkY, 56, 0.85, Math.round(this.damage * 0.8), W.YELLOW);
            game.audio.playWarningBeep();
          }
        }
      } else if (this.bossState === 'beam_charge') {
        this.vx = 0;
        this.vy = 0;
        this.bossBeamWarning = true;
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'beam_sweep';
          this.bossActionLabel = '🔥 炽阳激光横扫';
          this.bossPhaseTimer = enraged ? 2.6 : 2.2;
          game.audio.playBossBeam();
        }
      } else if (this.bossState === 'beam_sweep') {
        this.vx = dirX * effSpeed * 0.22;
        this.vy = dirY * effSpeed * 0.22;
        this.bossBeamActive = true;
        this.bossBeamAngle += dt * (enraged ? 0.92 : 0.72) * this.bossBeamDir;
        this.checkBossBeamHit(player, game);
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.6 : 2.1;
        }
      } else if (this.bossState === 'spiral') {
        this.vx = dirX * effSpeed * 0.35;
        this.vy = dirY * effSpeed * 0.35;
        this.shootTimer -= dt;
        if (this.shootTimer <= 0) {
          this.shootTimer = enraged ? 0.11 : 0.15;
          const arms = enraged ? 4 : 3;
          for (let i = 0; i < arms; i++) {
            const a = this.rotation * 2.2 + (i * Math.PI * 2) / arms;
            const col = i % 2 === 0 ? W.YELLOW : W.RED;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 230, Math.sin(a) * 230, Math.round(this.damage * 0.65), col, 6.5);
          }
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.6 : 2.1;
        }
      } else if (this.bossState === 'blink_charge') {
        this.vx = 0;
        this.vy = 0;
        if (this.bossPhaseTimer <= 0) {
          this.x = this.bossBlinkX;
          this.y = this.bossBlinkY;
          game.addShake(6);
          const count = enraged ? 14 : 10;
          for (let i = 0; i < count; i++) {
            const a = (i * Math.PI * 2) / count;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 255, Math.sin(a) * 255, Math.round(this.damage * 0.72), W.RED, 7, { shape: 'needle' });
          }
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.5 : 2.0;
        }
      }
    }

    // Boss 3: HIVE MATRIARCH — Swarm Summon, Cluster Splitting Mines, Aegis Shield Pulse
    updateMatriarch(dt, player, game, dirX, dirY, effSpeed, enraged, pace, W) {
      if (this.bossState === 'chase') {
        this.bossActionLabel = enraged ? '母巢暴走' : '虫群统御';
        this.vx = dirX * effSpeed * pace;
        this.vy = dirY * effSpeed * pace;
        if (this.bossPhaseTimer <= 0) {
          const skill = this.pickNextSkill(3);
          if (skill === 0) {
            this.bossState = 'summon';
            this.bossActionLabel = '⚠ 蜂群孵化增援';
            this.bossPhaseTimer = 1.1;
            const count = enraged ? 6 : 4;
            const diff = window.NeonSurvivor.CONFIG.DIFFICULTIES[game.difficultyId];
            for (let i = 0; i < count; i++) {
              const a = (i * Math.PI * 2) / count;
              const sx = this.x + Math.cos(a) * 62;
              const sy = this.y + Math.sin(a) * 62;
              const kind = i % 2 === 0 ? 'rusher' : 'drone';
              const minion = new Enemy(kind, sx, sy, 0.9 * diff.enemyHpMult, diff.enemyDmgMult, 1.08, false);
              game.enemies.push(minion);
              game.spawnParticle(sx, sy, W.YELLOW, 8, 0.35, Math.cos(a) * 60, Math.sin(a) * 60);
            }
            game.audio.playWarningBeep();
          } else if (skill === 1) {
            this.bossState = 'mines';
            this.bossActionLabel = '⚠ 定时分裂地雷';
            this.bossPhaseTimer = 1.4;
            const count = enraged ? 5 : 3;
            const baseAng = Math.atan2(player.y - this.y, player.x - this.x);
            for (let i = 0; i < count; i++) {
              const a = baseAng + (i - (count - 1) / 2) * 0.42;
              game.spawnEnemyBullet(
                this.x,
                this.y,
                Math.cos(a) * 165,
                Math.sin(a) * 165,
                Math.round(this.damage * 0.78),
                W.YELLOW,
                11,
                { shape: 'mine', splitTime: 1.15, splitCount: enraged ? 10 : 8 }
              );
            }
            game.audio.playNova();
          } else {
            this.bossState = 'aegis';
            this.bossActionLabel = '🛡 过载护盾脉冲';
            this.bossPhaseTimer = 2.1;
            this.shootTimer = 0.25;
            this.bossBurstLeft = 3;
          }
        }
      } else if (this.bossState === 'summon' || this.bossState === 'mines') {
        this.vx = dirX * effSpeed * 0.45;
        this.vy = dirY * effSpeed * 0.45;
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.8 : 2.3;
        }
      } else if (this.bossState === 'aegis') {
        this.shieldActive = true;
        this.vx = dirX * effSpeed * 0.35;
        this.vy = dirY * effSpeed * 0.35;
        this.shootTimer -= dt;
        if (this.shootTimer <= 0 && this.bossBurstLeft > 0) {
          this.bossBurstLeft--;
          this.shootTimer = 0.62;
          const count = enraged ? 14 : 10;
          const col = this.bossBurstLeft % 2 === 0 ? W.RED : W.YELLOW;
          for (let i = 0; i < count; i++) {
            const a = (i * Math.PI * 2) / count + this.rotation;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 215, Math.sin(a) * 215, Math.round(this.damage * 0.68), col, 7);
          }
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.8 : 2.3;
        }
      }
    }

    // Boss 4: VOID SINGULARITY — Gravity Pull, Aimed Red Fan Volleys, Orbital Cross Bombardment
    updateSingularity(dt, player, game, dirX, dirY, d, effSpeed, enraged, pace, W) {
      if (this.bossState === 'chase') {
        this.bossActionLabel = enraged ? '奇点坍缩' : '空间畸变';
        this.vx = dirX * effSpeed * pace;
        this.vy = dirY * effSpeed * pace;
        if (this.bossPhaseTimer <= 0) {
          const skill = this.pickNextSkill(3);
          if (skill === 0) {
            this.bossState = 'gravity';
            this.bossActionLabel = '⚠ 引力漩涡牵引';
            this.bossPhaseTimer = 2.4;
            this.shootTimer = 0.35;
            game.audio.playWarningBeep();
          } else if (skill === 1) {
            this.bossState = 'fan_volley';
            this.bossActionLabel = '⚠ 猩红扇面连射';
            this.bossPhaseTimer = 1.65;
            this.bossBurstLeft = enraged ? 4 : 3;
            this.shootTimer = 0.08;
          } else {
            this.bossState = 'bombardment';
            this.bossActionLabel = '⚠ 全域轰炸矩阵';
            this.bossPhaseTimer = 1.4;
            const zones = enraged ? 6 : 4;
            for (let i = 0; i < zones; i++) {
              const a = (i * Math.PI * 2) / zones + Math.random() * 0.3;
              const dist = i === 0 ? 10 : MathUtil.rand(95, 220);
              game.spawnHazardZone(
                player.x + Math.cos(a) * dist,
                player.y + Math.sin(a) * dist,
                74,
                1.0,
                Math.round(this.damage * 1.15),
                W.YELLOW,
                { crossBullets: 4 }
              );
            }
            game.audio.playWarningBeep();
          }
        }
      } else if (this.bossState === 'gravity') {
        this.bossGravityActive = true;
        this.vx = dirX * effSpeed * 0.2;
        this.vy = dirY * effSpeed * 0.2;

        // Pull player inward gently (counterable by moving/dashing)
        if (d > this.radius + 40 && d < 460 && player.dashTime <= 0) {
          const pullStrength = enraged ? 135 : 105;
          player.x -= dirX * pullStrength * dt;
          player.y -= dirY * pullStrength * dt;
        }

        this.shootTimer -= dt;
        if (this.shootTimer <= 0) {
          this.shootTimer = enraged ? 0.55 : 0.72;
          const count = enraged ? 12 : 9;
          for (let i = 0; i < count; i++) {
            const a = (i * Math.PI * 2) / count + this.rotation;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 195, Math.sin(a) * 195, Math.round(this.damage * 0.7), W.YELLOW, 7);
          }
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.6 : 2.1;
        }
      } else if (this.bossState === 'fan_volley') {
        this.vx = dirX * effSpeed * 0.4;
        this.vy = dirY * effSpeed * 0.4;
        this.shootTimer -= dt;
        if (this.shootTimer <= 0 && this.bossBurstLeft > 0) {
          this.bossBurstLeft--;
          this.shootTimer = enraged ? 0.34 : 0.44;
          const base = Math.atan2(player.y - this.y, player.x - this.x);
          const ways = enraged ? 7 : 5;
          for (let i = 0; i < ways; i++) {
            const a = base + (i - (ways - 1) / 2) * 0.16;
            game.spawnEnemyBullet(this.x, this.y, Math.cos(a) * 320, Math.sin(a) * 320, Math.round(this.damage * 0.75), W.RED, 7, { shape: 'needle' });
          }
        }
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.6 : 2.1;
        }
      } else if (this.bossState === 'bombardment') {
        this.vx = dirX * effSpeed * 0.45;
        this.vy = dirY * effSpeed * 0.45;
        if (this.bossPhaseTimer <= 0) {
          this.bossState = 'chase';
          this.bossPhaseTimer = enraged ? 1.6 : 2.1;
        }
      }
    }

    checkBossBeamHit(player, game) {
      const len = this.bossBeamLength;
      const halfW = 11 + player.radius * 0.75;
      for (let i = 0; i < this.bossBeamCount; i++) {
        const a = this.bossBeamAngle + (i * Math.PI * 2) / this.bossBeamCount;
        const bx = Math.cos(a);
        const by = Math.sin(a);
        const px = player.x - this.x;
        const py = player.y - this.y;
        const proj = px * bx + py * by;
        if (proj > 0 && proj < len) {
          const perp = Math.abs(px * -by + py * bx);
          if (perp < halfW) {
            game.hurtPlayer(Math.round(this.damage * 0.85), this.x, this.y);
            return;
          }
        }
      }
    }

    draw(ctx) {
      ctx.save();
      const W = window.NeonSurvivor.CONFIG.WARNING_COLORS;

      // Boss Telegraphs & Special Mechanics Visuals
      if (this.isBoss) {
        if (this.bossState === 'charge') {
          ctx.strokeStyle = W.RED;
          ctx.lineWidth = 4;
          ctx.setLineDash([12, 9]);
          ctx.beginPath();
          ctx.moveTo(this.x, this.y);
          ctx.lineTo(this.x + Math.cos(this.bossTargetAngle) * 440, this.y + Math.sin(this.bossTargetAngle) * 440);
          ctx.stroke();
          ctx.setLineDash([]);
        }

        if (this.bossBeamWarning || this.bossBeamActive) {
          for (let i = 0; i < this.bossBeamCount; i++) {
            const a = this.bossBeamAngle + (i * Math.PI * 2) / this.bossBeamCount;
            const ex = this.x + Math.cos(a) * this.bossBeamLength;
            const ey = this.y + Math.sin(a) * this.bossBeamLength;
            if (this.bossBeamWarning) {
              ctx.strokeStyle = 'rgba(255, 230, 0, 0.85)';
              ctx.lineWidth = 3;
              ctx.setLineDash([10, 8]);
              ctx.beginPath();
              ctx.moveTo(this.x, this.y);
              ctx.lineTo(ex, ey);
              ctx.stroke();
              ctx.setLineDash([]);
            } else {
              ctx.shadowColor = W.RED;
              ctx.shadowBlur = 20;
              ctx.strokeStyle = W.RED;
              ctx.lineWidth = 18;
              ctx.lineCap = 'round';
              ctx.beginPath();
              ctx.moveTo(this.x, this.y);
              ctx.lineTo(ex, ey);
              ctx.stroke();

              ctx.shadowBlur = 0;
              ctx.strokeStyle = W.YELLOW;
              ctx.lineWidth = 6;
              ctx.beginPath();
              ctx.moveTo(this.x, this.y);
              ctx.lineTo(ex, ey);
              ctx.stroke();
            }
          }
        }

        if (this.bossGravityActive) {
          const pulse = (performance.now() * 0.002) % 1;
          for (let r = 0; r < 3; r++) {
            const frac = (pulse + r / 3) % 1;
            const rad = 360 * (1 - frac) + 45;
            ctx.strokeStyle = `rgba(255, 230, 0, ${(1 - frac) * 0.45})`;
            ctx.lineWidth = 2.5;
            ctx.beginPath();
            ctx.arc(this.x, this.y, rad, 0, Math.PI * 2);
            ctx.stroke();
          }
        }
      }

      const fill = this.hitFlash > 0 ? '#ffffff' : this.color;
      ctx.fillStyle = fill;
      ctx.strokeStyle = this.hitFlash > 0 ? '#ffffff' : '#120714';
      ctx.lineWidth = 2;

      if (this.isElite || this.isBoss) {
        ctx.shadowColor = this.color;
        ctx.shadowBlur = this.isBoss ? 22 : 12;
      }

      if (this.shape === 'diamond') {
        drawPolygon(ctx, this.x, this.y, this.radius, 4, this.rotation);
        ctx.fill();
        ctx.stroke();
      } else if (this.shape === 'triangle') {
        ctx.beginPath();
        ctx.moveTo(this.x + Math.cos(this.rotation) * this.radius * 1.35, this.y + Math.sin(this.rotation) * this.radius * 1.35);
        ctx.lineTo(this.x + Math.cos(this.rotation + 2.4) * this.radius, this.y + Math.sin(this.rotation + 2.4) * this.radius);
        ctx.lineTo(this.x + Math.cos(this.rotation - 2.4) * this.radius, this.y + Math.sin(this.rotation - 2.4) * this.radius);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      } else if (this.shape === 'hex') {
        drawPolygon(ctx, this.x, this.y, this.radius, 6, this.rotation);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = 'rgba(255,230,0,0.28)';
        drawPolygon(ctx, this.x, this.y, this.radius * 0.45, 6, -this.rotation);
        ctx.fill();
      } else if (this.shape === 'square') {
        drawPolygon(ctx, this.x, this.y, this.radius, 4, this.rotation + Math.PI / 4);
        ctx.fill();
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(this.x, this.y, this.radius * 0.36, 0, Math.PI * 2);
        ctx.fillStyle = W.YELLOW;
        ctx.fill();
      } else if (this.shape === 'oct') {
        drawPolygon(ctx, this.x, this.y, this.radius, 8, this.rotation);
        ctx.fill();
        ctx.stroke();
      } else if (this.isBoss) {
        this.drawBossBody(ctx, W);
      }

      // Shield ring for Matriarch Aegis
      if (this.shieldActive) {
        ctx.shadowColor = W.YELLOW;
        ctx.shadowBlur = 14;
        ctx.strokeStyle = W.YELLOW;
        ctx.lineWidth = 4;
        ctx.setLineDash([12, 6]);
        ctx.beginPath();
        ctx.arc(this.x, this.y, this.radius + 11, this.rotation * 2, this.rotation * 2 + Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Slow / Freeze indicator ring
      if (this.slowTimer > 0) {
        ctx.shadowBlur = 0;
        ctx.strokeStyle = 'rgba(125, 243, 255, 0.85)';
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.arc(this.x, this.y, this.radius + 4, 0, Math.PI * 2);
        ctx.stroke();
      }

      // Mini HP bar for elites or damaged brutes
      if (!this.isBoss && this.hp < this.maxHp && (this.isElite || this.maxHp >= 60)) {
        ctx.shadowBlur = 0;
        const w = this.radius * 2;
        const h = 4;
        const bx = this.x - w / 2;
        const by = this.y - this.radius - 10;
        ctx.fillStyle = 'rgba(0,0,0,0.65)';
        ctx.fillRect(bx, by, w, h);
        ctx.fillStyle = this.isElite ? W.YELLOW : W.RED;
        ctx.fillRect(bx, by, w * Math.max(0, this.hp / this.maxHp), h);
      }

      ctx.restore();
    }

    drawBossBody(ctx, W) {
      const r = this.radius;
      const enraged = this.isEnraged();

      if (this.bossArchetype === 'overlord') {
        drawPolygon(ctx, this.x, this.y, r, 6, this.rotation);
        ctx.fill();
        ctx.lineWidth = 3.5;
        ctx.strokeStyle = W.YELLOW;
        ctx.stroke();

        drawPolygon(ctx, this.x, this.y, r * 0.62, 3, -this.rotation * 1.6);
        ctx.fillStyle = '#22050c';
        ctx.fill();
        ctx.strokeStyle = W.RED;
        ctx.stroke();
      } else if (this.bossArchetype === 'seraph') {
        // 8-pointed solar star
        ctx.beginPath();
        for (let i = 0; i < 16; i++) {
          const a = this.rotation + (i * Math.PI) / 8;
          const rad = i % 2 === 0 ? r * 1.15 : r * 0.56;
          const px = this.x + Math.cos(a) * rad;
          const py = this.y + Math.sin(a) * rad;
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        }
        ctx.closePath();
        ctx.fill();
        ctx.lineWidth = 3;
        ctx.strokeStyle = W.YELLOW;
        ctx.stroke();
      } else if (this.bossArchetype === 'matriarch') {
        drawPolygon(ctx, this.x, this.y, r, 8, this.rotation * 0.6);
        ctx.fill();
        ctx.lineWidth = 3.5;
        ctx.strokeStyle = W.AMBER;
        ctx.stroke();

        // Hive pods around shell
        ctx.fillStyle = W.YELLOW;
        for (let i = 0; i < 4; i++) {
          const a = -this.rotation + (i * Math.PI) / 2;
          ctx.beginPath();
          ctx.arc(this.x + Math.cos(a) * r * 0.55, this.y + Math.sin(a) * r * 0.55, 6, 0, Math.PI * 2);
          ctx.fill();
        }
      } else {
        // Void Singularity: dark abyssal core + warning red/yellow accretion rings
        ctx.fillStyle = '#18020b';
        ctx.strokeStyle = W.RED;
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.arc(this.x, this.y, r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        ctx.strokeStyle = W.YELLOW;
        ctx.lineWidth = 2.5;
        drawPolygon(ctx, this.x, this.y, r * 0.78, 4, this.rotation * 1.5);
        ctx.stroke();
        drawPolygon(ctx, this.x, this.y, r * 0.78, 4, -this.rotation * 1.5 + Math.PI / 4);
        ctx.stroke();
      }

      // Glowing warning core
      ctx.beginPath();
      ctx.arc(this.x, this.y, enraged ? 10 : 8, 0, Math.PI * 2);
      ctx.fillStyle = this.hitFlash > 0 ? '#ffffff' : enraged ? W.YELLOW : W.CORE;
      ctx.fill();
    }
  }
  Enemy._nextId = 1;

  window.NeonSurvivor.MathUtil = MathUtil;
  window.NeonSurvivor.Enemy = Enemy;
  window.NeonSurvivor.drawPolygon = drawPolygon;
})();
