(function () {
  window.NeonSurvivor = window.NeonSurvivor || {};

  const { CONFIG, SoundEngine, Enemy, WeaponSystem, MathUtil } = window.NeonSurvivor;

  class Game {
    constructor() {
      this.canvas = document.getElementById('game-canvas');
      this.ctx = this.canvas.getContext('2d');
      this.audio = new SoundEngine();
      this.weapons = new WeaponSystem(this);

      this.state = 'menu'; // menu | playing | upgrade | paused | gameover
      this.difficultyId = 'standard';
      this.aimMode = 'auto'; // auto | manual
      this.width = window.innerWidth;
      this.height = window.innerHeight;
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);

      this.keys = new Set();
      this.mouse = { x: this.width / 2, y: this.height / 2, worldX: 0, worldY: 0 };
      this.touchMove = { active: false, originX: 0, originY: 0, dx: 0, dy: 0 };

      this.camera = { x: 0, y: 0, shake: 0, zoom: 1, targetZoom: 1 };
      this.manualFovPreset = 0; // Cycles 0 (1.0x), 1 (1.18x), 2 (1.36x)
      this.manualFovMult = 1.0;
      this.bgStars = this.generateStars(90);

      this.bestRecord = this.loadBestRecord();
      this.currentChoices = [];
      this.rerollsLeft = 0;
      this.bannerTimer = 0;

      this.cacheDOM();
      this.bindEvents();
      this.resize();
      this.renderBestRecord();
      this.resetRunState();

      this.lastFrame = performance.now();
      requestAnimationFrame((t) => this.loop(t));
    }

    cacheDOM() {
      this.el = {
        hud: document.getElementById('hud'),
        xpFill: document.getElementById('xp-bar-fill'),
        level: document.getElementById('hud-level'),
        xpText: document.getElementById('hud-xp-text'),
        hpFill: document.getElementById('hp-bar-fill'),
        hpText: document.getElementById('hud-hp-text'),
        dashFill: document.getElementById('dash-bar-fill'),
        dashText: document.getElementById('hud-dash-text'),
        dodgeChance: document.getElementById('hud-dodge-chance'),
        fovText: document.getElementById('hud-fov'),
        timer: document.getElementById('hud-timer'),
        wave: document.getElementById('hud-wave'),
        kills: document.getElementById('hud-kills'),
        score: document.getElementById('hud-score'),
        bossHud: document.getElementById('boss-hud'),
        bossName: document.getElementById('boss-name'),
        bossPhaseTag: document.getElementById('boss-phase-tag'),
        bossHpText: document.getElementById('boss-hp-text'),
        bossBarFill: document.getElementById('boss-bar-fill'),
        loadoutDock: document.getElementById('loadout-dock'),
        banner: document.getElementById('event-banner'),

        screenStart: document.getElementById('screen-start'),
        screenUpgrade: document.getElementById('screen-upgrade'),
        screenPause: document.getElementById('screen-pause'),
        screenGameOver: document.getElementById('screen-gameover'),

        upgradeCards: document.getElementById('upgrade-cards'),
        btnReroll: document.getElementById('btn-reroll'),
        pauseStats: document.getElementById('pause-stats'),
        gameoverStats: document.getElementById('gameover-stats'),
        gameoverWeapons: document.getElementById('gameover-weapons'),
        newRecordTag: document.getElementById('new-record-tag'),

        bestBox: document.getElementById('best-record-box'),
        bestTime: document.getElementById('best-time'),
        bestKills: document.getElementById('best-kills'),
        bestScore: document.getElementById('best-score'),

        btnStart: document.getElementById('btn-start'),
        btnResume: document.getElementById('btn-resume'),
        btnRestartPause: document.getElementById('btn-restart-pause'),
        btnMenuPause: document.getElementById('btn-menu-pause'),
        btnRestart: document.getElementById('btn-restart'),
        btnMenu: document.getElementById('btn-menu'),
        btnMute: document.getElementById('btn-mute'),
        btnPause: document.getElementById('btn-pause'),
        btnFov: document.getElementById('btn-fov'),
        btnAimMode: document.getElementById('btn-aim-mode'),
        diffButtons: Array.from(document.querySelectorAll('.diff-btn')),
      };
    }

    bindEvents() {
      window.addEventListener('resize', () => this.resize());

      window.addEventListener('keydown', (e) => {
        const code = e.code;
        if (['Space', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(code)) {
          e.preventDefault();
        }
        this.keys.add(code);

        if (code === 'KeyM') {
          this.toggleMute();
          return;
        }
        if (code === 'KeyR' && this.state === 'playing') {
          this.toggleAimMode();
          return;
        }
        if (code === 'KeyV' && this.state === 'playing') {
          this.cycleManualFov();
          return;
        }
        if (code === 'KeyP' || code === 'Escape') {
          if (this.state === 'playing') this.pauseGame();
          else if (this.state === 'paused') this.resumeGame();
          return;
        }
        if (this.state === 'playing' && (code === 'Space' || code === 'ShiftLeft' || code === 'ShiftRight')) {
          this.tryDash();
          return;
        }
        if (this.state === 'upgrade') {
          if (code === 'Digit1') this.pickUpgrade(0);
          else if (code === 'Digit2') this.pickUpgrade(1);
          else if (code === 'Digit3') this.pickUpgrade(2);
          else if (code === 'KeyE') this.rerollUpgradeChoices();
        }
      });

      window.addEventListener('keyup', (e) => {
        this.keys.delete(e.code);
      });

      this.canvas.addEventListener('mousemove', (e) => {
        const rect = this.canvas.getBoundingClientRect();
        this.mouse.x = e.clientX - rect.left;
        this.mouse.y = e.clientY - rect.top;
      });

      this.canvas.addEventListener('wheel', (e) => {
        if (this.state !== 'playing') return;
        e.preventDefault();
        const delta = e.deltaY > 0 ? 0.08 : -0.08;
        this.manualFovMult = MathUtil.clamp(this.manualFovMult + delta, 0.92, 1.42);
        this.updateTargetZoom();
      }, { passive: false });

      this.canvas.addEventListener('touchstart', (e) => {
        if (this.state !== 'playing') return;
        const t = e.touches[0];
        this.touchMove.active = true;
        this.touchMove.originX = t.clientX;
        this.touchMove.originY = t.clientY;
        this.touchMove.dx = 0;
        this.touchMove.dy = 0;
      }, { passive: true });

      this.canvas.addEventListener('touchmove', (e) => {
        if (!this.touchMove.active) return;
        const t = e.touches[0];
        const dx = t.clientX - this.touchMove.originX;
        const dy = t.clientY - this.touchMove.originY;
        const len = Math.hypot(dx, dy);
        const maxR = 54;
        if (len > 4) {
          const factor = Math.min(1, len / maxR);
          this.touchMove.dx = (dx / len) * factor;
          this.touchMove.dy = (dy / len) * factor;
        } else {
          this.touchMove.dx = 0;
          this.touchMove.dy = 0;
        }
      }, { passive: true });

      const stopTouch = () => {
        this.touchMove.active = false;
        this.touchMove.dx = 0;
        this.touchMove.dy = 0;
      };
      this.canvas.addEventListener('touchend', stopTouch);
      this.canvas.addEventListener('touchcancel', stopTouch);

      this.el.diffButtons.forEach((btn) => {
        btn.addEventListener('click', () => {
          this.el.diffButtons.forEach((b) => b.classList.remove('active'));
          btn.classList.add('active');
          this.difficultyId = btn.dataset.diff;
        });
      });

      this.el.btnStart.addEventListener('click', () => this.startGame());
      this.el.btnResume.addEventListener('click', () => this.resumeGame());
      this.el.btnRestartPause.addEventListener('click', () => this.startGame());
      this.el.btnMenuPause.addEventListener('click', () => this.goToMenu());
      this.el.btnRestart.addEventListener('click', () => this.startGame());
      this.el.btnMenu.addEventListener('click', () => this.goToMenu());
      this.el.btnMute.addEventListener('click', () => this.toggleMute());
      this.el.btnReroll.addEventListener('click', () => this.rerollUpgradeChoices());
      this.el.btnPause.addEventListener('click', () => {
        if (this.state === 'playing') this.pauseGame();
        else if (this.state === 'paused') this.resumeGame();
      });
      this.el.btnFov.addEventListener('click', () => this.cycleManualFov());
      this.el.btnAimMode.addEventListener('click', () => this.toggleAimMode());
    }

    resize() {
      this.width = window.innerWidth;
      this.height = window.innerHeight;
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);
      this.canvas.width = Math.floor(this.width * this.dpr);
      this.canvas.height = Math.floor(this.height * this.dpr);
      this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    }

    generateStars(count) {
      const arr = [];
      for (let i = 0; i < count; i++) {
        arr.push({
          x: Math.random() * 2000,
          y: Math.random() * 2000,
          size: 1 + Math.random() * 1.8,
          parallax: 0.15 + Math.random() * 0.25,
          alpha: 0.18 + Math.random() * 0.4,
        });
      }
      return arr;
    }

    loadBestRecord() {
      try {
        const raw = localStorage.getItem(CONFIG.STORAGE_KEY);
        return raw ? JSON.parse(raw) : { score: 0, kills: 0, time: 0 };
      } catch {
        return { score: 0, kills: 0, time: 0 };
      }
    }

    saveBestRecord(rec) {
      this.bestRecord = rec;
      try {
        localStorage.setItem(CONFIG.STORAGE_KEY, JSON.stringify(rec));
      } catch {
        // Ignore storage restrictions
      }
    }

    renderBestRecord() {
      if (this.bestRecord.score > 0 || this.bestRecord.time > 0) {
        this.el.bestBox.classList.remove('hidden');
        this.el.bestTime.textContent = this.formatTime(this.bestRecord.time);
        this.el.bestKills.textContent = this.bestRecord.kills;
        this.el.bestScore.textContent = this.bestRecord.score;
      } else {
        this.el.bestBox.classList.add('hidden');
      }
    }

    resetRunState() {
      this.elapsed = 0;
      this.wave = 1;
      this.kills = 0;
      this.dodges = 0;
      this.score = 0;
      this.spawnTimer = 0.4;
      this.eliteTimer = 26;
      this.nextBossTime = 50;
      this.bossIndex = 0;
      this.bannerTimer = 0;
      this.globalMagnetTimer = 0;

      this.player = {
        x: 0,
        y: 0,
        vx: 0,
        vy: 0,
        facing: 0,
        radius: 15,
        hp: 110,
        maxHp: 110,
        regen: 0.5,
        speed: 232,
        magnetRadius: 116,
        damageMult: 1.0,
        critChance: 0.08,
        critMult: 1.75,
        cooldownMult: 1.0,
        dodgeChance: 0.06,
        fovScale: 1.0,
        visionRangeMult: 1.0,
        level: 1,
        xp: 0,
        xpToNext: 10,
        invuln: 0,
        hitFlash: 0,
        dodgeFlash: 0,
        dashCooldown: 2.4,
        dashCharges: 1,
        maxDashCharges: 1,
        dashRechargeTimer: 0,
        dashInvulnDur: 0.32,
        dashTime: 0,
        perfectDodgeWindow: 0,
        perfectDodgeUsed: false,
        dashDirX: 1,
        dashDirY: 0,
      };

      this.passives = {
        speed: 0,
        magnet: 0,
        vitality: 0,
        overclock: 0,
        crit: 0,
        optics: 0,
        evasion: 0,
      };

      this.weapons.reset();
      this.enemies = [];
      this.enemyBullets = [];
      this.hazardZones = [];
      this.gems = [];
      this.pickups = [];
      this.particles = [];
      this.floatingTexts = [];
      this.afterimages = [];
      this.manualFovPreset = 0;
      this.manualFovMult = 1.0;
      this.camera = { x: 0, y: 0, shake: 0, zoom: 1, targetZoom: 1 };
      this.el.banner.classList.add('hidden');
      this.el.bossHud.classList.add('hidden');
      this.renderLoadoutDock();
      this.syncHUD();
    }

    startGame() {
      this.audio.ensureContext();
      this.resetRunState();
      this.state = 'playing';
      this.el.screenStart.classList.add('hidden');
      this.el.screenPause.classList.add('hidden');
      this.el.screenGameOver.classList.add('hidden');
      this.el.screenUpgrade.classList.add('hidden');
      this.el.hud.classList.remove('hidden');
      this.showBanner('WAVE 1 // 躲避红黄警告弹幕，击杀升级 10 种超载武器', false, 2.8);
    }

    goToMenu() {
      this.state = 'menu';
      this.el.hud.classList.add('hidden');
      this.el.screenPause.classList.add('hidden');
      this.el.screenGameOver.classList.add('hidden');
      this.el.screenUpgrade.classList.add('hidden');
      this.el.screenStart.classList.remove('hidden');
      this.renderBestRecord();
    }

    pauseGame() {
      this.state = 'paused';
      this.el.pauseStats.innerHTML = this.buildSummaryHTML();
      this.el.screenPause.classList.remove('hidden');
    }

    resumeGame() {
      this.state = 'playing';
      this.el.screenPause.classList.add('hidden');
      this.lastFrame = performance.now();
    }

    toggleMute() {
      const muted = this.audio.toggleMute();
      this.el.btnMute.textContent = muted ? '🔇' : '🔊';
    }

    toggleAimMode() {
      this.aimMode = this.aimMode === 'auto' ? 'manual' : 'auto';
      this.el.btnAimMode.textContent = this.aimMode === 'auto' ? '自动瞄准' : '鼠标瞄准';
      this.showBanner(this.aimMode === 'auto' ? '瞄准切换：自动索敌模式' : '瞄准切换：鼠标精准瞄准', false, 1.5);
    }

    cycleManualFov() {
      const presets = [1.0, 1.18, 1.36];
      this.manualFovPreset = (this.manualFovPreset + 1) % presets.length;
      this.manualFovMult = presets[this.manualFovPreset];
      this.updateTargetZoom();
      const totalFov = (1 / this.camera.targetZoom).toFixed(2);
      this.showBanner(`🔭 战术视野切换：${totalFov}x`, false, 1.4);
    }

    updateTargetZoom() {
      const totalFov = MathUtil.clamp(this.player.fovScale * this.manualFovMult, 0.9, 2.25);
      this.camera.targetZoom = 1 / totalFov;
    }

    showBanner(text, isDanger = false, duration = 2.4) {
      this.el.banner.textContent = text;
      this.el.banner.classList.toggle('danger', isDanger);
      this.el.banner.classList.remove('hidden');
      this.bannerTimer = duration;
    }

    addShake(amount) {
      this.camera.shake = Math.min(18, Math.max(this.camera.shake, amount));
    }

    tryDash() {
      const p = this.player;
      if (p.dashCharges <= 0 || p.dashTime > 0) return;

      const input = this.getMoveVector();
      if (Math.hypot(input.x, input.y) > 0.1) {
        p.dashDirX = input.x;
        p.dashDirY = input.y;
      } else {
        p.dashDirX = Math.cos(p.facing);
        p.dashDirY = Math.sin(p.facing);
      }

      if (p.dashCharges === p.maxDashCharges) {
        p.dashRechargeTimer = p.dashCooldown;
      }
      p.dashCharges--;
      p.dashTime = 0.18;
      p.invuln = Math.max(p.invuln, p.dashInvulnDur);
      p.perfectDodgeWindow = p.dashInvulnDur + 0.05;
      p.perfectDodgeUsed = false;
      this.audio.playDash();
      this.addShake(3.5);

      for (let i = 0; i < 12; i++) {
        const a = Math.random() * Math.PI * 2;
        this.spawnParticle(p.x, p.y, '#00f0ff', 4.5, 0.25, Math.cos(a) * 115, Math.sin(a) * 115);
      }
    }

    getMoveVector() {
      let x = 0;
      let y = 0;
      if (this.keys.has('KeyW') || this.keys.has('ArrowUp')) y -= 1;
      if (this.keys.has('KeyS') || this.keys.has('ArrowDown')) y += 1;
      if (this.keys.has('KeyA') || this.keys.has('ArrowLeft')) x -= 1;
      if (this.keys.has('KeyD') || this.keys.has('ArrowRight')) x += 1;

      if (x === 0 && y === 0 && this.touchMove.active) {
        x = this.touchMove.dx;
        y = this.touchMove.dy;
      } else {
        const len = Math.hypot(x, y);
        if (len > 1) {
          x /= len;
          y /= len;
        }
      }
      return { x, y };
    }

    loop(now) {
      const rawDt = (now - this.lastFrame) / 1000;
      this.lastFrame = now;
      const dt = Math.min(0.05, Math.max(0, rawDt));

      if (this.state === 'playing') {
        this.update(dt);
      }
      this.render();
      requestAnimationFrame((t) => this.loop(t));
    }

    update(dt) {
      this.elapsed += dt;
      const p = this.player;

      if (this.bannerTimer > 0) {
        this.bannerTimer -= dt;
        if (this.bannerTimer <= 0) this.el.banner.classList.add('hidden');
      }

      if (this.globalMagnetTimer > 0) this.globalMagnetTimer -= dt;

      const newWave = 1 + Math.floor(this.elapsed / 32);
      if (newWave > this.wave) {
        this.wave = newWave;
        this.showBanner(`WAVE ${this.wave} // 敌群密度与强度提升`, false, 2.3);
      }

      if (p.hp < p.maxHp) {
        p.hp = Math.min(p.maxHp, p.hp + p.regen * dt);
      }
      if (p.invuln > 0) p.invuln -= dt;
      if (p.hitFlash > 0) p.hitFlash -= dt;
      if (p.dodgeFlash > 0) p.dodgeFlash -= dt;
      if (p.perfectDodgeWindow > 0) p.perfectDodgeWindow -= dt;

      // Multi-charge Phase Dodge recharge
      if (p.dashCharges < p.maxDashCharges) {
        p.dashRechargeTimer -= dt;
        if (p.dashRechargeTimer <= 0) {
          p.dashCharges++;
          p.dashRechargeTimer = p.dashCharges < p.maxDashCharges ? p.dashCooldown : 0;
        }
      }

      if (p.dashTime > 0) {
        p.dashTime -= dt;
        const dashSpeed = p.speed * 3.7;
        p.vx = p.dashDirX * dashSpeed;
        p.vy = p.dashDirY * dashSpeed;
        this.afterimages.push({ x: p.x, y: p.y, life: 0.2, maxLife: 0.2 });
      } else {
        const mv = this.getMoveVector();
        p.vx = mv.x * p.speed;
        p.vy = mv.y * p.speed;
        if (Math.hypot(mv.x, mv.y) > 0.08) {
          p.facing = Math.atan2(mv.y, mv.x);
        }
      }

      p.x += p.vx * dt;
      p.y += p.vy * dt;

      this.camera.x = MathUtil.lerp(this.camera.x, p.x, 1 - Math.exp(-9 * dt));
      this.camera.y = MathUtil.lerp(this.camera.y, p.y, 1 - Math.exp(-9 * dt));
      this.camera.zoom = MathUtil.lerp(this.camera.zoom, this.camera.targetZoom, 1 - Math.exp(-6.5 * dt));
      this.camera.shake = Math.max(0, this.camera.shake - 32 * dt);

      this.mouse.worldX = this.camera.x + (this.mouse.x - this.width / 2) / this.camera.zoom;
      this.mouse.worldY = this.camera.y + (this.mouse.y - this.height / 2) / this.camera.zoom;

      this.updateSpawner(dt);
      this.weapons.update(dt);
      this.updateEnemies(dt);
      this.updateHazardZones(dt);
      this.updateEnemyBullets(dt);
      this.updateGems(dt);
      this.updatePickups(dt);
      this.updateFX(dt);
      this.syncHUD();
    }

    updateSpawner(dt) {
      const diff = CONFIG.DIFFICULTIES[this.difficultyId];
      const maxEnemies = Math.min(190, Math.floor((40 + this.wave * 18) * diff.spawnRateMult));

      this.spawnTimer -= dt;
      if (this.spawnTimer <= 0 && this.enemies.length < maxEnemies) {
        const interval = Math.max(0.14, (0.84 - this.wave * 0.062) / diff.spawnRateMult);
        this.spawnTimer = interval;

        const batch = this.wave >= 4 ? (Math.random() < 0.45 ? 3 : 2) : (this.wave >= 2 && Math.random() < 0.5 ? 2 : 1);
        for (let i = 0; i < batch; i++) {
          this.spawnEnemy(this.pickEnemyType(), false);
        }
      }

      this.eliteTimer -= dt;
      if (this.eliteTimer <= 0) {
        this.eliteTimer = Math.max(16, 28 - this.wave * 1.3);
        const elitePool = this.wave >= 3 ? ['brute', 'splitter', 'sniper'] : ['drone', 'brute'];
        const chosen = elitePool[Math.floor(Math.random() * elitePool.length)];
        this.spawnEnemy(chosen, true);
        this.showBanner('⚡ 精英目标降临！击败必掉强力道具', false, 2.2);
      }

      // Rotating 4 Boss types starting at 50s, then every 55s
      if (this.elapsed >= this.nextBossTime) {
        this.nextBossTime += 55;
        const bossType = CONFIG.BOSS_ROTATION[this.bossIndex % CONFIG.BOSS_ROTATION.length];
        this.bossIndex++;
        const bossCfg = CONFIG.ENEMY_TYPES[bossType];
        this.spawnEnemy(bossType, false);
        this.audio.playBossWarning();
        this.addShake(9);
        this.showBanner(`⚠ BOSS #${this.bossIndex} // ${bossCfg.name} (${bossCfg.subtitle})`, true, 3.6);
      }
    }

    pickEnemyType() {
      const r = Math.random();
      if (this.wave === 1) {
        return r < 0.72 ? 'drone' : 'rusher';
      }
      if (this.wave === 2) {
        if (r < 0.45) return 'drone';
        if (r < 0.76) return 'rusher';
        return 'brute';
      }
      if (this.wave === 3) {
        if (r < 0.34) return 'drone';
        if (r < 0.58) return 'rusher';
        if (r < 0.78) return 'brute';
        return 'sniper';
      }
      if (r < 0.25) return 'drone';
      if (r < 0.47) return 'rusher';
      if (r < 0.66) return 'brute';
      if (r < 0.83) return 'sniper';
      return 'splitter';
    }

    spawnEnemy(typeKey, isElite) {
      const diff = CONFIG.DIFFICULTIES[this.difficultyId];
      const ang = Math.random() * Math.PI * 2;
      const zoom = Math.max(0.42, this.camera.zoom);
      const dist = Math.hypot(this.width / zoom, this.height / zoom) * 0.54 + MathUtil.rand(55, 145);
      const x = this.player.x + Math.cos(ang) * dist;
      const y = this.player.y + Math.sin(ang) * dist;

      const isBoss = !!CONFIG.ENEMY_TYPES[typeKey].isBoss;
      const timeScale = 1 + this.elapsed / 95;
      const bossCycleScale = isBoss ? 1 + Math.floor((this.bossIndex - 1) / 4) * 0.75 + ((this.bossIndex - 1) % 4) * 0.12 : 1;
      const hpScale = timeScale * diff.enemyHpMult * bossCycleScale;
      const dmgScale = (1 + this.elapsed / 185) * diff.enemyDmgMult;
      const speedScale = (1 + Math.min(0.45, this.elapsed / 320)) * diff.enemySpeedMult;

      const enemy = new Enemy(typeKey, x, y, hpScale, dmgScale, speedScale, isElite);
      this.enemies.push(enemy);
    }

    updateEnemies(dt) {
      const p = this.player;
      const enemies = this.enemies;
      const zoom = Math.max(0.42, this.camera.zoom);
      const despawnDistSq = Math.pow(Math.max(this.width / zoom, this.height / zoom) * 1.45, 2);

      for (let i = enemies.length - 1; i >= 0; i--) {
        const e = enemies[i];
        e.update(dt, p, this);

        const dx = e.x - p.x;
        const dy = e.y - p.y;
        const dSq = dx * dx + dy * dy;
        if (!e.isBoss && dSq > despawnDistSq) {
          const ang = Math.random() * Math.PI * 2;
          const r = Math.hypot(this.width / zoom, this.height / zoom) * 0.56;
          e.x = p.x + Math.cos(ang) * r;
          e.y = p.y + Math.sin(ang) * r;
          continue;
        }

        const hitR = p.radius + e.radius - 3;
        if (dSq < hitR * hitR) {
          this.hurtPlayer(e.damage, e.x, e.y);
        }
      }

      const len = enemies.length;
      for (let i = 0; i < len; i++) {
        const a = enemies[i];
        for (let j = i + 1; j < len; j++) {
          const b = enemies[j];
          const dx = b.x - a.x;
          const dy = b.y - a.y;
          const minD = a.radius + b.radius;
          const dSq = dx * dx + dy * dy;
          if (dSq > 0.01 && dSq < minD * minD) {
            const d = Math.sqrt(dSq);
            const push = (minD - d) * 0.28;
            const nx = dx / d;
            const ny = dy / d;
            if (!a.isBoss) {
              a.x -= nx * push;
              a.y -= ny * push;
            }
            if (!b.isBoss) {
              b.x += nx * push;
              b.y += ny * push;
            }
          }
        }
      }
    }

    spawnHazardZone(x, y, radius, delay, damage, color, extra = {}) {
      this.hazardZones.push({
        x,
        y,
        radius,
        delay,
        maxDelay: delay,
        damage,
        color: color || CONFIG.WARNING_COLORS.RED,
        ringBullets: extra.ringBullets || 0,
        crossBullets: extra.crossBullets || 0,
      });
    }

    updateHazardZones(dt) {
      const p = this.player;
      const W = CONFIG.WARNING_COLORS;
      for (let i = this.hazardZones.length - 1; i >= 0; i--) {
        const z = this.hazardZones[i];
        z.delay -= dt;
        if (z.delay <= 0) {
          // Detonate warning zone
          this.audio.playExplosion();
          this.addShake(5);
          for (let k = 0; k < 14; k++) {
            const a = Math.random() * Math.PI * 2;
            const spd = MathUtil.rand(55, 165);
            this.spawnParticle(z.x, z.y, k % 2 === 0 ? W.RED : W.YELLOW, 5.5, 0.34, Math.cos(a) * spd, Math.sin(a) * spd);
          }

          const dSq = MathUtil.distSq(p.x, p.y, z.x, z.y);
          if (dSq <= (z.radius + p.radius * 0.6) * (z.radius + p.radius * 0.6)) {
            this.hurtPlayer(z.damage, z.x, z.y);
          }

          if (z.ringBullets > 0) {
            for (let k = 0; k < z.ringBullets; k++) {
              const a = (k * Math.PI * 2) / z.ringBullets;
              this.spawnEnemyBullet(z.x, z.y, Math.cos(a) * 205, Math.sin(a) * 205, Math.round(z.damage * 0.65), W.YELLOW, 6.5);
            }
          }
          if (z.crossBullets > 0) {
            for (let k = 0; k < z.crossBullets; k++) {
              const a = (k * Math.PI * 2) / z.crossBullets;
              this.spawnEnemyBullet(z.x, z.y, Math.cos(a) * 240, Math.sin(a) * 240, Math.round(z.damage * 0.65), W.RED, 6.8, { shape: 'needle' });
            }
          }

          this.hazardZones.splice(i, 1);
        }
      }
    }

    // All enemy bullets strictly use warning red/yellow colors!
    spawnEnemyBullet(x, y, vx, vy, damage, color, radius, opts = {}) {
      const W = CONFIG.WARNING_COLORS;
      const safeColor = color === W.YELLOW || color === W.AMBER ? W.YELLOW : W.RED;
      this.enemyBullets.push({
        x,
        y,
        vx,
        vy,
        damage,
        color: safeColor,
        radius,
        shape: opts.shape || 'orb', // orb | needle | mine
        splitTime: opts.splitTime || 0,
        splitCount: opts.splitCount || 0,
        life: opts.splitTime ? opts.splitTime + 0.2 : 4.2,
      });
    }

    updateEnemyBullets(dt) {
      const p = this.player;
      const W = CONFIG.WARNING_COLORS;
      for (let i = this.enemyBullets.length - 1; i >= 0; i--) {
        const b = this.enemyBullets[i];
        b.x += b.vx * dt;
        b.y += b.vy * dt;
        b.life -= dt;

        // Cluster Mine splits into warning-red shrapnel!
        if (b.shape === 'mine' && b.splitTime > 0) {
          b.splitTime -= dt;
          if (b.splitTime <= 0) {
            this.audio.playExplosion();
            const count = b.splitCount || 8;
            for (let k = 0; k < count; k++) {
              const a = (k * Math.PI * 2) / count;
              this.spawnEnemyBullet(b.x, b.y, Math.cos(a) * 240, Math.sin(a) * 240, Math.round(b.damage * 0.8), W.RED, 6.5, { shape: 'needle' });
            }
            this.enemyBullets.splice(i, 1);
            continue;
          }
        }

        const r = b.radius + p.radius - 2;
        const dx = p.x - b.x;
        const dy = p.y - b.y;
        if (dx * dx + dy * dy <= r * r) {
          this.hurtPlayer(b.damage, b.x, b.y);
          this.enemyBullets.splice(i, 1);
          continue;
        }
        if (b.life <= 0) this.enemyBullets.splice(i, 1);
      }
    }

    hurtPlayer(damage, srcX, srcY) {
      const p = this.player;

      // Active Phase Dodge -> Perfect Dodge trigger when dodging through attacks!
      if (p.invuln > 0) {
        if (p.perfectDodgeWindow > 0 && !p.perfectDodgeUsed) {
          this.triggerPerfectDodge();
        }
        return;
      }

      // Passive Evasion roll
      if (Math.random() < p.dodgeChance) {
        this.triggerPassiveDodge();
        return;
      }

      p.hp -= damage;
      p.invuln = 0.48;
      p.hitFlash = 0.22;
      this.audio.playPlayerHit();
      this.addShake(9);
      this.spawnFloatingText(p.x, p.y - 20, `-${damage}`, '#ff2244', 16);

      const ang = Math.atan2(p.y - srcY, p.x - srcX);
      for (let i = 0; i < 12; i++) {
        const a = ang + MathUtil.rand(-1, 1);
        const spd = MathUtil.rand(70, 180);
        this.spawnParticle(p.x, p.y, '#ff2244', 4.5, 0.32, Math.cos(a) * spd, Math.sin(a) * spd);
      }

      if (p.hp <= 0) {
        p.hp = 0;
        this.triggerGameOver();
      }
    }

    triggerPassiveDodge() {
      const p = this.player;
      p.invuln = 0.36;
      p.dodgeFlash = 0.28;
      this.dodges++;
      this.score += 15;
      this.audio.playDodge();
      this.spawnFloatingText(p.x, p.y - 24, '闪避!', '#7df3ff', 17);
      this.weapons.shockwaves.push({
        x: p.x,
        y: p.y,
        radius: 10,
        maxRadius: 56,
        color: '#7df3ff',
        life: 0.2,
        maxLife: 0.2,
      });
      for (let i = 0; i < 9; i++) {
        const a = Math.random() * Math.PI * 2;
        const spd = MathUtil.rand(65, 150);
        this.spawnParticle(p.x, p.y, '#7df3ff', 3.8, 0.24, Math.cos(a) * spd, Math.sin(a) * spd);
      }
    }

    triggerPerfectDodge() {
      const p = this.player;
      p.perfectDodgeUsed = true;
      p.dodgeFlash = 0.36;
      this.dodges++;
      this.score += 45;
      this.audio.playPerfectDodge();
      this.spawnFloatingText(p.x, p.y - 28, '★ 完美闪避!', '#00ffa6', 19);

      if (p.dashCharges < p.maxDashCharges) {
        p.dashRechargeTimer = Math.max(0.05, p.dashRechargeTimer - p.dashCooldown * 0.45);
      }

      const clearRadius = 115;
      const clearSq = clearRadius * clearRadius;
      for (let i = this.enemyBullets.length - 1; i >= 0; i--) {
        const b = this.enemyBullets[i];
        const dx = b.x - p.x;
        const dy = b.y - p.y;
        if (dx * dx + dy * dy <= clearSq) {
          this.spawnParticle(b.x, b.y, '#00ffa6', 4, 0.24, 0, 0);
          this.enemyBullets.splice(i, 1);
        }
      }

      this.weapons.shockwaves.push({
        x: p.x,
        y: p.y,
        radius: 12,
        maxRadius: clearRadius,
        color: '#00ffa6',
        life: 0.26,
        maxLife: 0.26,
      });
    }

    damageEnemy(enemy, dmg, isCrit, kbX, kbY, color, quiet = false) {
      if (enemy.hp <= 0) return;
      const { killed, actualDmg } = enemy.takeDamage(dmg, kbX, kbY);

      if (!quiet) this.audio.playHit();
      if (this.floatingTexts.length < 70) {
        const txt = enemy.shieldActive ? `${actualDmg}🛡` : isCrit ? `${actualDmg}!` : `${actualDmg}`;
        const txtCol = isCrit ? '#5cffd6' : '#ffffff';
        this.spawnFloatingText(
          enemy.x + MathUtil.rand(-10, 10),
          enemy.y - enemy.radius,
          txt,
          txtCol,
          isCrit ? 17 : 13
        );
      }

      for (let i = 0; i < (isCrit ? 4 : 2); i++) {
        const a = Math.random() * Math.PI * 2;
        const spd = MathUtil.rand(45, 130);
        this.spawnParticle(enemy.x, enemy.y, color, 3.2, 0.22, Math.cos(a) * spd, Math.sin(a) * spd);
      }

      if (killed) {
        this.onEnemyKilled(enemy);
      }
    }

    onEnemyKilled(enemy) {
      const idx = this.enemies.indexOf(enemy);
      if (idx !== -1) this.enemies.splice(idx, 1);

      this.kills++;
      this.score += enemy.score;
      this.audio.playKill();

      const burstCount = enemy.isBoss ? 36 : enemy.isElite ? 18 : 8;
      for (let i = 0; i < burstCount; i++) {
        const a = Math.random() * Math.PI * 2;
        const spd = MathUtil.rand(50, enemy.isBoss ? 290 : 170);
        this.spawnParticle(enemy.x, enemy.y, enemy.color, enemy.isBoss ? 6.5 : 4.2, 0.42, Math.cos(a) * spd, Math.sin(a) * spd);
      }

      if (enemy.splitsInto > 0) {
        const diff = CONFIG.DIFFICULTIES[this.difficultyId];
        for (let k = 0; k < enemy.splitsInto; k++) {
          const a = (k * Math.PI * 2) / enemy.splitsInto;
          const child = new Enemy('rusher', enemy.x + Math.cos(a) * 16, enemy.y + Math.sin(a) * 16, 0.7 * diff.enemyHpMult, diff.enemyDmgMult, 1.05, false);
          child.radius = 9;
          child.color = '#ff7043';
          this.enemies.push(child);
        }
      }

      const diff = CONFIG.DIFFICULTIES[this.difficultyId];
      const xpVal = Math.max(1, Math.round(enemy.xp * diff.xpMult));
      if (enemy.isBoss) {
        for (let k = 0; k < 12; k++) {
          const a = (k * Math.PI * 2) / 12;
          this.spawnGem(enemy.x + Math.cos(a) * 30, enemy.y + Math.sin(a) * 30, Math.ceil(xpVal / 5));
        }
        this.spawnPickup(enemy.x - 24, enemy.y, 'heal');
        this.spawnPickup(enemy.x + 24, enemy.y, 'magnet');
        this.addShake(14);
        this.showBanner(`★ ${enemy.name} 已击破！海量经验与补给掉落`, false, 3.0);
      } else {
        this.spawnGem(enemy.x, enemy.y, xpVal);
        if (enemy.isElite) {
          const kinds = ['heal', 'magnet', 'emp'];
          this.spawnPickup(enemy.x, enemy.y, kinds[Math.floor(Math.random() * kinds.length)]);
        } else if (Math.random() < 0.02) {
          const r = Math.random();
          const kind = r < 0.52 ? 'heal' : r < 0.82 ? 'magnet' : 'emp';
          this.spawnPickup(enemy.x, enemy.y, kind);
        }
      }
    }

    spawnGem(x, y, value) {
      if (this.gems.length > 150) {
        const oldest = this.gems[0];
        oldest.value += value;
        oldest.tier = oldest.value >= 16 ? 2 : oldest.value >= 7 ? 1 : 0;
        return;
      }
      const tier = value >= 16 ? 2 : value >= 7 ? 1 : 0;
      this.gems.push({ x, y, value, tier, bob: Math.random() * Math.PI * 2, magnetized: false });
    }

    spawnPickup(x, y, kind) {
      this.pickups.push({ x, y, kind, bob: Math.random() * Math.PI * 2, life: 32 });
    }

    updateGems(dt) {
      const p = this.player;
      const pullRadius = this.globalMagnetTimer > 0 ? 2400 : p.magnetRadius;
      const pullSq = pullRadius * pullRadius;

      for (let i = this.gems.length - 1; i >= 0; i--) {
        const g = this.gems[i];
        g.bob += dt * 4;
        const dx = p.x - g.x;
        const dy = p.y - g.y;
        const dSq = dx * dx + dy * dy;

        if (dSq < pullSq) g.magnetized = true;
        if (g.magnetized) {
          const d = Math.sqrt(dSq) || 1;
          const speed = this.globalMagnetTimer > 0 ? 700 : 490;
          g.x += (dx / d) * speed * dt;
          g.y += (dy / d) * speed * dt;
        }

        if (dSq < (p.radius + 10) * (p.radius + 10)) {
          this.gems.splice(i, 1);
          this.gainXP(g.value);
          this.audio.playGem();
          if (this.state !== 'playing') break;
        }
      }
    }

    updatePickups(dt) {
      const p = this.player;
      for (let i = this.pickups.length - 1; i >= 0; i--) {
        const pk = this.pickups[i];
        pk.bob += dt * 4.5;
        pk.life -= dt;
        if (pk.life <= 0) {
          this.pickups.splice(i, 1);
          continue;
        }
        const dx = p.x - pk.x;
        const dy = p.y - pk.y;
        const dSq = dx * dx + dy * dy;
        if (dSq < 115 * 115) {
          const d = Math.sqrt(dSq) || 1;
          pk.x += (dx / d) * 330 * dt;
          pk.y += (dy / d) * 330 * dt;
        }
        if (dSq < (p.radius + 16) * (p.radius + 16)) {
          this.collectPickup(pk);
          this.pickups.splice(i, 1);
        }
      }
    }

    collectPickup(pk) {
      const p = this.player;
      this.audio.playPickup();

      if (pk.kind === 'heal') {
        const heal = Math.round(p.maxHp * 0.35);
        p.hp = Math.min(p.maxHp, p.hp + heal);
        this.spawnFloatingText(p.x, p.y - 24, `+${heal} HP`, '#39ff9e', 18);
      } else if (pk.kind === 'magnet') {
        this.globalMagnetTimer = 1.6;
        this.spawnFloatingText(p.x, p.y - 24, '全图磁吸！', '#00f0ff', 18);
      } else if (pk.kind === 'emp') {
        this.addShake(13);
        this.audio.playNova();
        this.weapons.shockwaves.push({
          x: p.x,
          y: p.y,
          radius: 16,
          maxRadius: 480,
          color: '#00f0ff',
          life: 0.45,
          maxLife: 0.45,
        });
        this.enemyBullets.length = 0;
        this.hazardZones.length = 0;
        for (let i = this.enemies.length - 1; i >= 0; i--) {
          const e = this.enemies[i];
          const dmg = e.isBoss ? Math.round(e.maxHp * 0.14) : 9999;
          this.damageEnemy(e, dmg, true, 0, 0, '#00f0ff', true);
        }
        this.spawnFloatingText(p.x, p.y - 24, 'EMP 清屏脉冲！', '#c76bff', 19);
      }
    }

    gainXP(amount) {
      const p = this.player;
      p.xp += amount;
      this.score += amount * 2;
      if (p.xp >= p.xpToNext) {
        p.xp -= p.xpToNext;
        p.level++;
        // Smooth XP curve so players can push weapons up to Lv.8 in a single session
        p.xpToNext = Math.round(10 + p.level * 5.8 + Math.pow(p.level, 1.32) * 1.55);
        this.openUpgradeModal();
      }
    }

    openUpgradeModal() {
      const options = this.rollUpgradeChoices();
      if (options.length === 0) {
        this.player.hp = Math.min(this.player.maxHp, this.player.hp + 30);
        this.score += 300;
        this.spawnFloatingText(this.player.x, this.player.y - 24, '全武装满级 +30 HP', '#5cffd6', 18);
        return;
      }

      this.state = 'upgrade';
      this.rerollsLeft = 1;
      this.audio.playLevelUp();
      this.renderUpgradeCards(options);
      this.el.screenUpgrade.classList.remove('hidden');
    }

    renderUpgradeCards(options) {
      this.currentChoices = options;
      this.el.upgradeCards.innerHTML = '';

      options.forEach((opt, idx) => {
        const card = document.createElement('button');
        const isMaxNext = opt.kind === 'weapon' && opt.nextLvl === opt.maxLvl;
        card.className = `upgrade-card ${opt.kind === 'passive' ? 'passive' : ''} ${opt.isNew ? 'new-badge-card' : ''} ${isMaxNext ? 'max-tier-card' : ''}`;
        const tagClass = opt.isNew ? 'new' : opt.kind === 'passive' ? 'passive' : '';
        const tagLabel = opt.isNew
          ? 'NEW 武器'
          : isMaxNext
            ? `★ 满级 LV.${opt.nextLvl}`
            : `LV.${opt.currentLvl} → LV.${opt.nextLvl}/${opt.maxLvl}`;

        card.innerHTML = `
          <div class="card-top">
            <span class="card-key">${idx + 1}</span>
            <span class="card-tag ${tagClass}">${tagLabel}</span>
          </div>
          <div class="card-icon">${opt.icon}</div>
          <div class="card-title">${opt.name}</div>
          <div class="card-desc">${opt.desc}</div>
          <div class="card-next">${opt.nextEffect}</div>
        `;
        card.addEventListener('click', () => this.pickUpgrade(idx));
        this.el.upgradeCards.appendChild(card);
      });

      this.el.btnReroll.disabled = this.rerollsLeft <= 0;
      this.el.btnReroll.textContent = this.rerollsLeft > 0
        ? `🎲 免费刷新选项 (${this.rerollsLeft}/1)`
        : '🎲 本次升级已刷新';
    }

    rerollUpgradeChoices() {
      if (this.state !== 'upgrade' || this.rerollsLeft <= 0) return;
      this.rerollsLeft--;
      const excludeIds = new Set(this.currentChoices.map((c) => `${c.kind}:${c.id}`));
      let next = this.rollUpgradeChoices(excludeIds);
      if (next.length < 3) next = this.rollUpgradeChoices();
      this.audio.playLaser();
      this.renderUpgradeCards(next);
    }

    rollUpgradeChoices(excludeSet = null) {
      const pool = [];
      Object.values(CONFIG.WEAPONS).forEach((w) => {
        const cur = this.weapons.getLevel(w.id);
        if (cur < w.maxLevel) {
          if (excludeSet && excludeSet.has(`weapon:${w.id}`)) return;
          pool.push({
            id: w.id,
            kind: 'weapon',
            name: w.name,
            icon: w.icon,
            desc: w.desc,
            currentLvl: cur,
            nextLvl: cur + 1,
            maxLvl: w.maxLevel,
            isNew: cur === 0,
            nextEffect: w.levels[cur].desc,
            weight: cur === 0 ? 1.15 : 1.1,
          });
        }
      });

      Object.values(CONFIG.PASSIVES).forEach((ps) => {
        const cur = this.passives[ps.id] || 0;
        if (cur < ps.maxLevel) {
          if (excludeSet && excludeSet.has(`passive:${ps.id}`)) return;
          pool.push({
            id: ps.id,
            kind: 'passive',
            name: ps.name,
            icon: ps.icon,
            desc: ps.desc,
            currentLvl: cur,
            nextLvl: cur + 1,
            maxLvl: ps.maxLevel,
            isNew: false,
            nextEffect: ps.nextDesc(cur + 1),
            weight: 0.78,
          });
        }
      });

      const picked = [];
      while (picked.length < 3 && pool.length > 0) {
        const totalW = pool.reduce((s, x) => s + x.weight, 0);
        let r = Math.random() * totalW;
        let chosenIdx = 0;
        for (let i = 0; i < pool.length; i++) {
          r -= pool[i].weight;
          if (r <= 0) {
            chosenIdx = i;
            break;
          }
        }
        picked.push(pool.splice(chosenIdx, 1)[0]);
      }
      return picked;
    }

    pickUpgrade(index) {
      const opt = this.currentChoices[index];
      if (!opt) return;

      if (opt.kind === 'weapon') {
        this.weapons.upgrade(opt.id);
      } else {
        this.applyPassive(opt.id);
      }

      this.el.screenUpgrade.classList.add('hidden');
      this.renderLoadoutDock();
      this.syncHUD();
      this.state = 'playing';
      this.lastFrame = performance.now();
      this.audio.playPickup();

      if (this.player.xp >= this.player.xpToNext) {
        this.gainXP(0);
      }
    }

    applyPassive(id) {
      const p = this.player;
      this.passives[id] = (this.passives[id] || 0) + 1;
      const lvl = this.passives[id];
      if (id === 'speed') {
        p.speed = Math.round(p.speed * 1.11);
        p.dashCooldown = Math.max(0.95, p.dashCooldown * 0.9);
      } else if (id === 'magnet') {
        p.magnetRadius += 48;
      } else if (id === 'vitality') {
        p.maxHp += 30;
        p.hp = Math.min(p.maxHp, p.hp + 35);
        p.regen += 1.4;
      } else if (id === 'overclock') {
        p.cooldownMult = Math.max(0.42, p.cooldownMult * 0.9);
      } else if (id === 'crit') {
        p.damageMult += 0.15;
        p.critChance = Math.min(0.70, p.critChance + 0.07);
        p.critMult += 0.15;
      } else if (id === 'optics') {
        p.fovScale = 1 + lvl * 0.14;
        p.visionRangeMult = 1 + lvl * 0.10;
        this.updateTargetZoom();
      } else if (id === 'evasion') {
        p.dodgeChance = Math.min(0.60, p.dodgeChance + 0.09);
        p.dashInvulnDur += 0.04;
        if (lvl === 3 || lvl === 6) {
          p.maxDashCharges++;
          p.dashCharges = Math.min(p.maxDashCharges, p.dashCharges + 1);
        }
      }
    }

    triggerGameOver() {
      this.state = 'gameover';
      this.audio.playGameOver();

      const isNewBest = this.score > this.bestRecord.score;
      const nextBest = {
        score: Math.max(this.bestRecord.score, this.score),
        kills: Math.max(this.bestRecord.kills, this.kills),
        time: Math.max(this.bestRecord.time, Math.floor(this.elapsed)),
      };
      this.saveBestRecord(nextBest);

      this.el.newRecordTag.classList.toggle('hidden', !isNewBest);
      this.el.gameoverStats.innerHTML = this.buildSummaryHTML();
      this.el.gameoverWeapons.innerHTML = this.buildLoadoutHTML();
      this.el.screenGameOver.classList.remove('hidden');
    }

    buildSummaryHTML() {
      return `
        <div class="summary-cell"><span>存活时间</span><strong>${this.formatTime(this.elapsed)}</strong></div>
        <div class="summary-cell"><span>最终得分</span><strong>${this.score}</strong></div>
        <div class="summary-cell"><span>总击杀 / 闪避</span><strong>${this.kills} / ${this.dodges}</strong></div>
        <div class="summary-cell"><span>等级 / 视野</span><strong>LV.${this.player.level} · ${(1 / this.camera.targetZoom).toFixed(2)}x</strong></div>
      `;
    }

    buildLoadoutHTML() {
      let html = '';
      Object.values(CONFIG.WEAPONS).forEach((w) => {
        const lvl = this.weapons.getLevel(w.id);
        if (lvl > 0) {
          const maxCls = lvl >= w.maxLevel ? 'maxed' : '';
          html += `<div class="loadout-slot ${maxCls}"><span class="slot-icon">${w.icon}</span><span class="slot-name">${w.name}</span><span class="slot-lvl">${lvl >= w.maxLevel ? 'MAX' : `Lv.${lvl}`}</span></div>`;
        }
      });
      Object.values(CONFIG.PASSIVES).forEach((ps) => {
        const lvl = this.passives[ps.id];
        if (lvl > 0) {
          const maxCls = lvl >= ps.maxLevel ? 'maxed' : '';
          html += `<div class="loadout-slot passive ${maxCls}"><span class="slot-icon">${ps.icon}</span><span class="slot-name">${ps.name}</span><span class="slot-lvl">${lvl >= ps.maxLevel ? 'MAX' : `Lv.${lvl}`}</span></div>`;
        }
      });
      return html;
    }

    renderLoadoutDock() {
      this.el.loadoutDock.innerHTML = this.buildLoadoutHTML();
    }

    syncHUD() {
      const p = this.player;
      const xpPct = MathUtil.clamp((p.xp / p.xpToNext) * 100, 0, 100);
      this.el.xpFill.style.width = `${xpPct}%`;
      this.el.level.textContent = `LV. ${p.level}`;
      this.el.xpText.textContent = `${Math.floor(p.xp)} / ${p.xpToNext} XP`;

      const hpPct = MathUtil.clamp((p.hp / p.maxHp) * 100, 0, 100);
      this.el.hpFill.style.width = `${hpPct}%`;
      this.el.hpText.textContent = `${Math.ceil(p.hp)} / ${p.maxHp}`;

      const dashReadyPct = p.dashCharges >= p.maxDashCharges
        ? 100
        : MathUtil.clamp((1 - p.dashRechargeTimer / p.dashCooldown) * 100, 0, 100);
      this.el.dashFill.style.width = `${dashReadyPct}%`;
      this.el.dashText.textContent = p.dashCharges > 0
        ? `${p.dashCharges}/${p.maxDashCharges} READY`
        : `0/${p.maxDashCharges} ${p.dashRechargeTimer.toFixed(1)}s`;
      this.el.dodgeChance.textContent = `${Math.round(p.dodgeChance * 100)}%`;
      this.el.fovText.textContent = `${(1 / this.camera.zoom).toFixed(2)}x`;

      this.el.timer.textContent = this.formatTime(this.elapsed);
      this.el.wave.textContent = `WAVE ${this.wave}`;
      this.el.kills.textContent = this.kills;
      this.el.score.textContent = this.score;

      const boss = this.enemies.find((e) => e.isBoss);
      if (boss) {
        this.el.bossHud.classList.remove('hidden');
        const bpct = MathUtil.clamp((boss.hp / boss.maxHp) * 100, 0, 100);
        this.el.bossName.textContent = `${boss.name} · ${boss.subtitle}`;
        this.el.bossPhaseTag.textContent = boss.bossActionLabel;
        this.el.bossHpText.textContent = `${Math.ceil(bpct)}%`;
        this.el.bossBarFill.style.width = `${bpct}%`;
      } else {
        this.el.bossHud.classList.add('hidden');
      }
    }

    findNearestEnemy(x, y, maxRange = Infinity) {
      let best = null;
      let bestDistSq = maxRange * maxRange;
      for (let i = 0; i < this.enemies.length; i++) {
        const e = this.enemies[i];
        if (e.hp <= 0) continue;
        const dx = e.x - x;
        const dy = e.y - y;
        const dSq = dx * dx + dy * dy;
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          best = e;
        }
      }
      return best;
    }

    spawnParticle(x, y, color, size, life, vx, vy) {
      if (this.particles.length > 260) return;
      this.particles.push({ x, y, color, size, life, maxLife: life, vx, vy });
    }

    spawnFloatingText(x, y, text, color, size = 14) {
      this.floatingTexts.push({ x, y, text, color, size, life: 0.62, maxLife: 0.62, vy: -46 });
    }

    updateFX(dt) {
      for (let i = this.particles.length - 1; i >= 0; i--) {
        const pt = this.particles[i];
        pt.x += pt.vx * dt;
        pt.y += pt.vy * dt;
        pt.vx *= Math.exp(-3.5 * dt);
        pt.vy *= Math.exp(-3.5 * dt);
        pt.life -= dt;
        if (pt.life <= 0) this.particles.splice(i, 1);
      }

      for (let i = this.floatingTexts.length - 1; i >= 0; i--) {
        const ft = this.floatingTexts[i];
        ft.y += ft.vy * dt;
        ft.vy *= Math.exp(-2.8 * dt);
        ft.life -= dt;
        if (ft.life <= 0) this.floatingTexts.splice(i, 1);
      }

      for (let i = this.afterimages.length - 1; i >= 0; i--) {
        this.afterimages[i].life -= dt;
        if (this.afterimages[i].life <= 0) this.afterimages.splice(i, 1);
      }
    }

    formatTime(sec) {
      const s = Math.max(0, Math.floor(sec));
      const m = Math.floor(s / 60);
      const r = s % 60;
      return `${String(m).padStart(2, '0')}:${String(r).padStart(2, '0')}`;
    }

    // ==================== Rendering ====================
    render() {
      const ctx = this.ctx;
      const w = this.width;
      const h = this.height;

      ctx.fillStyle = '#060913';
      ctx.fillRect(0, 0, w, h);

      const shakeX = this.camera.shake > 0 ? (Math.random() - 0.5) * this.camera.shake : 0;
      const shakeY = this.camera.shake > 0 ? (Math.random() - 0.5) * this.camera.shake : 0;
      const camX = this.camera.x + shakeX;
      const camY = this.camera.y + shakeY;
      const zoom = this.camera.zoom;

      this.drawParallaxStars(ctx, camX, camY, w, h);
      this.drawNeonGrid(ctx, camX, camY, w, h, zoom);

      ctx.save();
      ctx.translate(w / 2, h / 2);
      ctx.scale(zoom, zoom);
      ctx.translate(-camX, -camY);

      // Under-player weapon effects (EMP aura)
      this.weapons.drawUnderPlayer(ctx);

      // Boss Telegraphed Warning Hazard Zones (on floor, high-contrast red/yellow)
      this.drawHazardZones(ctx);

      // Gems & Pickups
      this.drawGems(ctx);
      this.drawPickups(ctx);

      // Dash afterimages
      for (let i = 0; i < this.afterimages.length; i++) {
        const img = this.afterimages[i];
        const a = Math.max(0, img.life / img.maxLife) * 0.45;
        ctx.fillStyle = `rgba(0, 240, 255, ${a})`;
        ctx.beginPath();
        ctx.arc(img.x, img.y, this.player.radius * 0.9, 0, Math.PI * 2);
        ctx.fill();
      }

      // Enemies
      for (let i = 0; i < this.enemies.length; i++) {
        this.enemies[i].draw(ctx);
      }

      // Player
      this.drawPlayer(ctx);

      // Player weapon effects (strictly cool/allied colors)
      this.weapons.drawOverEntities(ctx);

      // Particles
      for (let i = 0; i < this.particles.length; i++) {
        const pt = this.particles[i];
        const alpha = Math.max(0, pt.life / pt.maxLife);
        ctx.globalAlpha = alpha;
        ctx.fillStyle = pt.color;
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, pt.size * alpha, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.globalAlpha = 1;

      // Enemy Warning Bullets rendered ON TOP of allied weapons & particles for 100% dodge clarity!
      this.drawEnemyBullets(ctx);

      // Floating damage numbers
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (let i = 0; i < this.floatingTexts.length; i++) {
        const ft = this.floatingTexts[i];
        const alpha = Math.max(0, ft.life / ft.maxLife);
        ctx.globalAlpha = alpha;
        ctx.font = `800 ${ft.size}px "Cascadia Code", Consolas, monospace`;
        ctx.fillStyle = '#040812';
        ctx.fillText(ft.text, ft.x + 1.5, ft.y + 1.5);
        ctx.fillStyle = ft.color;
        ctx.fillText(ft.text, ft.x, ft.y);
      }
      ctx.globalAlpha = 1;

      ctx.restore();

      this.drawVignette(ctx, w, h);
    }

    drawParallaxStars(ctx, camX, camY, w, h) {
      ctx.save();
      for (let i = 0; i < this.bgStars.length; i++) {
        const st = this.bgStars[i];
        const sx = ((st.x - camX * st.parallax) % w + w) % w;
        const sy = ((st.y - camY * st.parallax) % h + h) % h;
        ctx.fillStyle = `rgba(140, 210, 255, ${st.alpha})`;
        ctx.fillRect(sx, sy, st.size, st.size);
      }
      ctx.restore();
    }

    drawNeonGrid(ctx, camX, camY, w, h, zoom = 1) {
      const gridSize = 72 * zoom;
      const originX = w / 2 - camX * zoom;
      const originY = h / 2 - camY * zoom;
      const offsetX = ((originX % gridSize) + gridSize) % gridSize;
      const offsetY = ((originY % gridSize) + gridSize) % gridSize;

      ctx.save();
      ctx.strokeStyle = 'rgba(0, 240, 255, 0.065)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = offsetX; x < w; x += gridSize) {
        ctx.moveTo(x, 0);
        ctx.lineTo(x, h);
      }
      for (let y = offsetY; y < h; y += gridSize) {
        ctx.moveTo(0, y);
        ctx.lineTo(w, y);
      }
      ctx.stroke();

      const major = gridSize * 4;
      const mx = ((originX % major) + major) % major;
      const my = ((originY % major) + major) % major;
      ctx.fillStyle = 'rgba(157, 92, 255, 0.22)';
      for (let x = mx; x < w; x += major) {
        for (let y = my; y < h; y += major) {
          ctx.fillRect(x - 1.5, y - 1.5, 3, 3);
        }
      }
      ctx.restore();
    }

    drawHazardZones(ctx) {
      if (this.hazardZones.length === 0) return;
      const W = CONFIG.WARNING_COLORS;
      ctx.save();
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.font = '800 18px "Cascadia Code", Consolas, sans-serif';

      for (let i = 0; i < this.hazardZones.length; i++) {
        const z = this.hazardZones[i];
        const progress = 1 - MathUtil.clamp(z.delay / z.maxDelay, 0, 1);

        // Translucent danger fill
        ctx.fillStyle = z.color === W.YELLOW
          ? `rgba(255, 230, 0, ${0.10 + progress * 0.16})`
          : `rgba(255, 34, 68, ${0.12 + progress * 0.20})`;
        ctx.beginPath();
        ctx.arc(z.x, z.y, z.radius, 0, Math.PI * 2);
        ctx.fill();

        // Expanding inner fill showing exact detonation timing
        ctx.fillStyle = z.color === W.YELLOW
          ? 'rgba(255, 230, 0, 0.22)'
          : 'rgba(255, 34, 68, 0.26)';
        ctx.beginPath();
        ctx.arc(z.x, z.y, z.radius * progress, 0, Math.PI * 2);
        ctx.fill();

        // High-contrast dashed outer border
        ctx.strokeStyle = z.color;
        ctx.lineWidth = 2.8;
        ctx.setLineDash([8, 6]);
        ctx.beginPath();
        ctx.arc(z.x, z.y, z.radius, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);

        // Warning mark
        ctx.fillStyle = W.YELLOW;
        ctx.fillText('!', z.x, z.y);
      }
      ctx.restore();
    }

    drawGems(ctx) {
      // Strictly cool allied gem colors so gems NEVER resemble yellow/red enemy bullets
      const colors = ['#00f0ff', '#b47cff', '#66ffe0'];
      ctx.save();
      for (let i = 0; i < this.gems.length; i++) {
        const g = this.gems[i];
        const s = 4.6 + g.tier * 1.8;
        const bobY = Math.sin(g.bob) * 2.2;
        ctx.fillStyle = colors[g.tier];
        ctx.beginPath();
        ctx.moveTo(g.x, g.y - s + bobY);
        ctx.lineTo(g.x + s * 0.78, g.y + bobY);
        ctx.lineTo(g.x, g.y + s + bobY);
        ctx.lineTo(g.x - s * 0.78, g.y + bobY);
        ctx.closePath();
        ctx.fill();
      }
      ctx.restore();
    }

    drawPickups(ctx) {
      const styleMap = {
        heal: { color: '#39ff9e', label: '+' },
        magnet: { color: '#00f0ff', label: 'M' },
        emp: { color: '#c76bff', label: '⚡' },
      };
      ctx.save();
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.font = '800 13px "Cascadia Code", Consolas, sans-serif';
      for (let i = 0; i < this.pickups.length; i++) {
        const pk = this.pickups[i];
        const st = styleMap[pk.kind];
        const bobY = Math.sin(pk.bob) * 3.5;

        ctx.shadowColor = st.color;
        ctx.shadowBlur = 14;
        ctx.fillStyle = 'rgba(8, 16, 30, 0.92)';
        ctx.strokeStyle = st.color;
        ctx.lineWidth = 2.4;
        ctx.beginPath();
        ctx.arc(pk.x, pk.y + bobY, 13, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        ctx.shadowBlur = 0;
        ctx.fillStyle = st.color;
        ctx.fillText(st.label, pk.x, pk.y + bobY + 0.5);
      }
      ctx.restore();
    }

    drawPlayer(ctx) {
      const p = this.player;
      ctx.save();
      ctx.translate(p.x, p.y);

      ctx.strokeStyle = 'rgba(0, 240, 255, 0.08)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(0, 0, p.magnetRadius, 0, Math.PI * 2);
      ctx.stroke();

      if (p.invuln > 0 && Math.floor(p.invuln * 24) % 2 === 0 && p.dashTime <= 0) {
        ctx.globalAlpha = 0.55;
      }

      if (p.dodgeFlash > 0) {
        ctx.strokeStyle = `rgba(125, 243, 255, ${p.dodgeFlash * 2.5})`;
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(0, 0, p.radius + 9 + (0.36 - p.dodgeFlash) * 18, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.shadowColor = p.hitFlash > 0 ? '#ff2244' : p.dodgeFlash > 0 ? '#00ffa6' : '#00f0ff';
      ctx.shadowBlur = 20;
      ctx.fillStyle = p.hitFlash > 0 ? '#ff2244' : p.dodgeFlash > 0 ? '#a8fff0' : '#00f0ff';
      ctx.beginPath();
      ctx.arc(0, 0, p.radius, 0, Math.PI * 2);
      ctx.fill();

      ctx.shadowBlur = 0;
      ctx.fillStyle = '#071326';
      ctx.beginPath();
      ctx.arc(0, 0, p.radius * 0.62, 0, Math.PI * 2);
      ctx.fill();

      ctx.rotate(p.facing);
      ctx.fillStyle = '#ffffff';
      ctx.beginPath();
      ctx.moveTo(p.radius + 5, 0);
      ctx.lineTo(p.radius - 5, -5);
      ctx.lineTo(p.radius - 5, 5);
      ctx.closePath();
      ctx.fill();

      ctx.restore();
    }

    drawEnemyBullets(ctx) {
      if (this.enemyBullets.length === 0) return;
      const W = CONFIG.WARNING_COLORS;
      const now = performance.now();

      ctx.save();
      for (let i = 0; i < this.enemyBullets.length; i++) {
        const b = this.enemyBullets[i];

        if (b.shape === 'needle') {
          const ang = Math.atan2(b.vy, b.vx);
          ctx.save();
          ctx.translate(b.x, b.y);
          ctx.rotate(ang);
          ctx.shadowColor = b.color;
          ctx.shadowBlur = 12;
          // High-contrast dark crimson outer border so bullet stands out on ANY background
          ctx.strokeStyle = '#290008';
          ctx.lineWidth = 3;
          ctx.fillStyle = b.color;
          ctx.beginPath();
          ctx.moveTo(b.radius * 1.75, 0);
          ctx.lineTo(-b.radius * 0.9, -b.radius * 0.82);
          ctx.lineTo(-b.radius * 0.45, 0);
          ctx.lineTo(-b.radius * 0.9, b.radius * 0.82);
          ctx.closePath();
          ctx.stroke();
          ctx.fill();

          ctx.shadowBlur = 0;
          ctx.fillStyle = W.CORE;
          ctx.beginPath();
          ctx.arc(b.radius * 0.25, 0, b.radius * 0.35, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        } else if (b.shape === 'mine') {
          // Blinking warning-yellow cluster mine that splits into red shrapnel
          const blink = Math.floor(now * 0.018) % 2 === 0;
          const ringColor = blink ? W.RED : W.YELLOW;
          ctx.save();
          ctx.translate(b.x, b.y);
          ctx.rotate(now * 0.005);
          ctx.shadowColor = ringColor;
          ctx.shadowBlur = 16;
          ctx.fillStyle = ringColor;
          ctx.strokeStyle = '#290008';
          ctx.lineWidth = 2.5;
          ctx.beginPath();
          for (let k = 0; k < 8; k++) {
            const a = (k * Math.PI) / 4;
            const rad = k % 2 === 0 ? b.radius * 1.25 : b.radius * 0.65;
            if (k === 0) ctx.moveTo(Math.cos(a) * rad, Math.sin(a) * rad);
            else ctx.lineTo(Math.cos(a) * rad, Math.sin(a) * rad);
          }
          ctx.closePath();
          ctx.stroke();
          ctx.fill();

          ctx.shadowBlur = 0;
          ctx.fillStyle = W.CORE;
          ctx.beginPath();
          ctx.arc(0, 0, b.radius * 0.35, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        } else {
          // Classic high-visibility Red / Yellow Warning Orb with dark danger rim + hot core
          ctx.shadowColor = b.color;
          ctx.shadowBlur = 12;
          ctx.fillStyle = '#290008';
          ctx.beginPath();
          ctx.arc(b.x, b.y, b.radius + 1.8, 0, Math.PI * 2);
          ctx.fill();

          ctx.fillStyle = b.color;
          ctx.beginPath();
          ctx.arc(b.x, b.y, b.radius, 0, Math.PI * 2);
          ctx.fill();

          ctx.shadowBlur = 0;
          ctx.fillStyle = W.CORE;
          ctx.beginPath();
          ctx.arc(b.x, b.y, b.radius * 0.45, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      ctx.restore();
    }

    drawVignette(ctx, w, h) {
      const hpRatio = this.player.hp / this.player.maxHp;
      const grad = ctx.createRadialGradient(w / 2, h / 2, Math.min(w, h) * 0.34, w / 2, h / 2, Math.max(w, h) * 0.72);
      grad.addColorStop(0, 'rgba(0, 0, 0, 0)');
      if (this.state === 'playing' && hpRatio < 0.32) {
        const pulse = 0.25 + 0.16 * Math.sin(performance.now() * 0.01);
        grad.addColorStop(1, `rgba(255, 34, 68, ${pulse})`);
      } else {
        grad.addColorStop(1, 'rgba(2, 4, 10, 0.56)');
      }
      ctx.fillStyle = grad;
      ctx.fillRect(0, 0, w, h);
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    window.neonSurvivorGame = new Game();
  });
})();
