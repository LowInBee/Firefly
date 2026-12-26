(function () {
  window.NeonSurvivor = window.NeonSurvivor || {};

  class SoundEngine {
    constructor() {
      this.ctx = null;
      this.muted = false;
      this.lastPlay = {};
      this.gemCombo = 0;
      this.lastGemTime = 0;
    }

    ensureContext() {
      if (this.muted) return null;
      if (!this.ctx) {
        const AudioCtx = window.AudioContext || window.webkitAudioContext;
        if (!AudioCtx) return null;
        this.ctx = new AudioCtx();
      }
      if (this.ctx.state === 'suspended') {
        this.ctx.resume().catch(() => {});
      }
      return this.ctx;
    }

    toggleMute() {
      this.muted = !this.muted;
      return this.muted;
    }

    canPlay(key, minGapMs) {
      const now = performance.now();
      if (this.lastPlay[key] && now - this.lastPlay[key] < minGapMs) {
        return false;
      }
      this.lastPlay[key] = now;
      return true;
    }

    tone(type, freqStart, freqEnd, duration, gainPeak, delay = 0) {
      const ctx = this.ensureContext();
      if (!ctx) return;

      const t0 = ctx.currentTime + delay;
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();
      osc.type = type;
      osc.frequency.setValueAtTime(freqStart, t0);
      if (freqEnd !== freqStart) {
        osc.frequency.exponentialRampToValueAtTime(Math.max(20, freqEnd), t0 + duration);
      }

      gain.gain.setValueAtTime(0.0001, t0);
      gain.gain.linearRampToValueAtTime(gainPeak, t0 + 0.008);
      gain.gain.exponentialRampToValueAtTime(0.0001, t0 + duration);

      osc.connect(gain);
      gain.connect(ctx.destination);
      osc.start(t0);
      osc.stop(t0 + duration + 0.02);
    }

    noise(duration, gainPeak, filterFreq = 1200) {
      const ctx = this.ensureContext();
      if (!ctx) return;

      const bufferSize = Math.max(1, Math.floor(ctx.sampleRate * duration));
      const buffer = ctx.createBuffer(1, bufferSize, ctx.sampleRate);
      const data = buffer.getChannelData(0);
      for (let i = 0; i < bufferSize; i++) {
        data[i] = (Math.random() * 2 - 1) * (1 - i / bufferSize);
      }

      const src = ctx.createBufferSource();
      src.buffer = buffer;

      const filter = ctx.createBiquadFilter();
      filter.type = 'bandpass';
      filter.frequency.value = filterFreq;

      const gain = ctx.createGain();
      const t0 = ctx.currentTime;
      gain.gain.setValueAtTime(gainPeak, t0);
      gain.gain.exponentialRampToValueAtTime(0.0001, t0 + duration);

      src.connect(filter);
      filter.connect(gain);
      gain.connect(ctx.destination);
      src.start(t0);
    }

    playLaser() {
      if (!this.canPlay('laser', 55)) return;
      this.tone('triangle', 880, 260, 0.09, 0.065);
    }

    playLightning() {
      if (!this.canPlay('lightning', 110)) return;
      this.tone('sawtooth', 1200, 320, 0.12, 0.055);
      this.noise(0.08, 0.04, 2400);
    }

    playNova() {
      if (!this.canPlay('nova', 150)) return;
      this.tone('sine', 210, 52, 0.32, 0.14);
      this.tone('triangle', 480, 140, 0.22, 0.06);
    }

    playMissile() {
      if (!this.canPlay('missile', 90)) return;
      this.tone('sawtooth', 320, 620, 0.11, 0.045);
    }

    playExplosion() {
      if (!this.canPlay('explosion', 75)) return;
      this.tone('sine', 140, 38, 0.19, 0.11);
      this.noise(0.14, 0.065, 520);
    }

    playHit() {
      if (!this.canPlay('hit', 40)) return;
      this.tone('square', 220, 110, 0.045, 0.032);
    }

    playKill() {
      if (!this.canPlay('kill', 50)) return;
      this.tone('triangle', 460, 190, 0.075, 0.045);
    }

    playGem() {
      if (!this.canPlay('gem', 35)) return;
      const now = performance.now();
      if (now - this.lastGemTime < 420) {
        this.gemCombo = Math.min(14, this.gemCombo + 1);
      } else {
        this.gemCombo = 0;
      }
      this.lastGemTime = now;
      const baseFreq = 520 * Math.pow(1.055, this.gemCombo);
      this.tone('sine', baseFreq, baseFreq * 1.24, 0.08, 0.055);
    }

    playDash() {
      if (!this.canPlay('dash', 150)) return;
      this.tone('sine', 280, 740, 0.12, 0.07);
      this.noise(0.11, 0.05, 1800);
    }

    playDodge() {
      if (!this.canPlay('dodge', 110)) return;
      this.tone('sine', 640, 1280, 0.12, 0.065);
      this.tone('triangle', 960, 1480, 0.09, 0.04, 0.03);
    }

    playPerfectDodge() {
      if (!this.canPlay('perfectDodge', 140)) return;
      this.tone('sine', 880, 1760, 0.14, 0.085);
      this.tone('triangle', 1320, 2093, 0.16, 0.07, 0.055);
    }

    playPlayerHit() {
      if (!this.canPlay('playerHit', 140)) return;
      this.tone('sawtooth', 165, 55, 0.22, 0.13);
      this.noise(0.16, 0.08, 420);
    }

    playLevelUp() {
      const notes = [523.25, 659.25, 783.99, 1046.5];
      notes.forEach((n, i) => {
        this.tone('triangle', n, n * 1.01, 0.18, 0.085, i * 0.07);
      });
    }

    playPickup() {
      const notes = [660, 880, 1174.66];
      notes.forEach((n, i) => {
        this.tone('sine', n, n, 0.13, 0.075, i * 0.055);
      });
    }

    playBossWarning() {
      [0, 0.24, 0.48].forEach((d) => {
        this.tone('sawtooth', 190, 140, 0.18, 0.1, d);
      });
    }

    playWarningBeep() {
      if (!this.canPlay('warnBeep', 160)) return;
      this.tone('square', 920, 740, 0.09, 0.055);
      this.tone('square', 1120, 920, 0.09, 0.05, 0.1);
    }

    playBossBeam() {
      if (!this.canPlay('bossBeam', 200)) return;
      this.tone('sawtooth', 150, 95, 0.42, 0.11);
      this.noise(0.28, 0.06, 900);
    }

    playFrost() {
      if (!this.canPlay('frost', 80)) return;
      this.tone('sine', 1320, 1760, 0.08, 0.045);
      this.tone('triangle', 980, 620, 0.09, 0.035, 0.02);
    }

    playRailgun() {
      if (!this.canPlay('railgun', 140)) return;
      this.tone('sawtooth', 420, 72, 0.28, 0.11);
      this.tone('triangle', 1480, 420, 0.16, 0.06);
      this.noise(0.14, 0.05, 2200);
    }

    playGameOver() {
      const notes = [392, 311.13, 261.63, 196];
      notes.forEach((n, i) => {
        this.tone('sawtooth', n, n * 0.92, 0.24, 0.08, i * 0.11);
      });
    }
  }

  window.NeonSurvivor.SoundEngine = SoundEngine;
})();
