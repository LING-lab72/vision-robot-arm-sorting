// 2026-12-23: 网页语音识别 —— 浏览器麦克风录音 → 16 kHz 单声道 16 位 WAV → POST /api/interact/wav
// （板上 WeNet 转写 → 同一条 /api/interact/voice 判定并执行）。点一下开始，说完再点一下结束，最多 10 秒。
// 进来就能用：开始录音前自动向网关发一次“武装”（不需要先手动勾选），其余不需要任何配置。
import { armInteract, fetchInteract, sendVoiceWav } from "./api.js";

const joinFloats = (chunks) => {
  const n = chunks.reduce((a, c) => a + c.length, 0);
  const out = new Float32Array(n);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
};

const toWav = (samples, sr) => {
  const ratio = sr / 16000;
  const n = Math.max(1, Math.floor(samples.length / ratio));
  const pcm = new Int16Array(n);
  for (let i = 0; i < n; i++) {
    const x = i * ratio;
    const i0 = Math.floor(x), i1 = Math.min(samples.length - 1, i0 + 1), t = x - i0;
    const v = Math.max(-1, Math.min(1, samples[i0] * (1 - t) + samples[i1] * t));
    pcm[i] = v < 0 ? v * 0x8000 : v * 0x7fff;
  }
  const buf = new ArrayBuffer(44 + pcm.length * 2);
  const dv = new DataView(buf);
  const put = (o, s) => { for (let i = 0; i < s.length; i++) dv.setUint8(o + i, s.charCodeAt(i)); };
  put(0, "RIFF"); dv.setUint32(4, 36 + pcm.length * 2, true); put(8, "WAVE"); put(12, "fmt ");
  dv.setUint32(16, 16, true); dv.setUint16(20, 1, true); dv.setUint16(22, 1, true);
  dv.setUint32(24, 16000, true); dv.setUint32(28, 32000, true); dv.setUint16(32, 2, true); dv.setUint16(34, 16, true);
  put(36, "data"); dv.setUint32(40, pcm.length * 2, true);
  new Int16Array(buf, 44).set(pcm);
  return new Blob([buf], { type: "audio/wav" });
};

/**
 * One recorder per button. Callbacks: onState(buttonText, stateText), onResult(payload), onArmed(state),
 * onError(message). `toggle()` starts/stops; max 10 s then it stops by itself.
 */
export function createVoiceRecorder({ onState = () => {}, onResult = () => {}, onArmed = () => {}, onError = () => {} } = {}) {
  let recording = null;

  const stop = async () => {
    if (!recording) return;
    const r = recording;
    recording = null;
    onState("🎤 说话", "");
    clearTimeout(r.timer);
    try { r.processor.disconnect(); } catch { /* already gone */ }
    try { r.src.disconnect(); } catch { /* already gone */ }
    try { r.zero.disconnect(); } catch { /* already gone */ }
    try { r.stream.getTracks().forEach((t) => t.stop()); } catch { /* already gone */ }
    try { await r.ctx.close(); } catch { /* already closed */ }
    const blob = toWav(joinFloats(r.chunks), r.sr);
    if (blob.size <= 44) { onState("🎤 说话", "没有录到声音"); return; }
    onState("🎤 说话", "识别中…");
    try {
      const payload = await sendVoiceWav(blob);
      onState("🎤 说话", "");
      onResult(payload);
    } catch (e) { onState("🎤 说话", ""); onError(e.message || String(e)); }
  };

  const start = async () => {
    if (!navigator.mediaDevices?.getUserMedia) return;
    try {                              // arm only when needed (an already-armed gateway emits no arm event)
      let st = null;
      try { st = await fetchInteract(); } catch { /* ignore */ }
      if (!st || !st.armed) onArmed(await armInteract(true));
    } catch { /* the gateway also arms the WAV path itself */ }
    try {
      const stream = await navigator.mediaDevices.getUserMedia({ audio: true });
      const ctx = new (window.AudioContext || window.webkitAudioContext)();
      const src = ctx.createMediaStreamSource(stream);
      const processor = ctx.createScriptProcessor(4096, 1, 1);
      const zero = ctx.createGain();
      zero.gain.value = 0;                          // 不把麦克风回放到扬声器
      const chunks = [];
      const r = { stream, ctx, src, processor, zero, chunks, sr: ctx.sampleRate, timer: null };
      processor.onaudioprocess = (e) => { if (recording === r) chunks.push(new Float32Array(e.inputBuffer.getChannelData(0))); };
      src.connect(processor); processor.connect(zero); zero.connect(ctx.destination);
      r.timer = setTimeout(() => { if (recording === r) stop(); }, 10000);
      recording = r;
      onState("⏹ 结束", "录音中… 再点一下结束，最多 10 秒");
    } catch (e) {
      onState("🎤 说话", "");
      onError(`打不开麦克风：${e.message}`);
    }
  };

  return { toggle: () => (recording ? stop() : start()), start, stop, isRecording: () => !!recording };
}
