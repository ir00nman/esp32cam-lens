'use strict';

// ======================== BLE Constants (match firmware/src/main.cpp) ========================
const BLE_SERVICE_UUID   = 'c0de0001-7374-4b2a-9a10-e532ca000001';
const BLE_CHAR_CMD_UUID  = 'c0de0002-7374-4b2a-9a10-e532ca000001';
const BLE_CHAR_META_UUID = 'c0de0003-7374-4b2a-9a10-e532ca000001';
const BLE_CHAR_DATA_UUID = 'c0de0004-7374-4b2a-9a10-e532ca000001';

const CMD_CAPTURE       = 0x01;
const CMD_CAPTURE_FLASH = 0x02;
const CMD_ACK_FRAME     = 0x04;
const CMD_RESEND_CHUNKS = 0x05;

// ======================== Providers (ported & minimized from Chrome crawler) ========================
const PROVIDERS = {
  clodex:     { label: 'Clodex',         baseUrl: 'https://clodex.xyz/v1',                                    hint: 'Ключ создаётся на clodex.xyz/keys' },
  openai:     { label: 'OpenAI',         baseUrl: 'https://api.openai.com/v1',                                hint: '' },
  gemini:     { label: 'Google Gemini',  baseUrl: 'https://generativelanguage.googleapis.com/v1beta/openai',  hint: 'Ключ из Google AI Studio' },
  openrouter: { label: 'OpenRouter',     baseUrl: 'https://openrouter.ai/api/v1',                             hint: 'Сотни vision-моделей через один ключ' },
  groq:       { label: 'Groq',           baseUrl: 'https://api.groq.com/openai/v1',                           hint: 'Очень быстрые ответы' },
  xai:        { label: 'xAI',            baseUrl: 'https://api.x.ai/v1',                                      hint: '' },
  anthropic:  { label: 'Anthropic API',  baseUrl: 'https://api.anthropic.com/v1',                             hint: 'OpenAI-совместимый эндпоинт' },
  mistral:    { label: 'Mistral',        baseUrl: 'https://api.mistral.ai/v1',                                hint: '' },
  together:   { label: 'Together AI',    baseUrl: 'https://api.together.xyz/v1',                              hint: '' },
  deepseek:   { label: 'DeepSeek',       baseUrl: 'https://api.deepseek.com/v1',                              hint: '' },
  custom:     { label: 'Свой сервер',    baseUrl: '',                                                         hint: 'Любой OpenAI-совместимый URL вида https://host/v1' }
};

const DEFAULT_SYSTEM_PROMPT = `Ты голосовой ассистент, чей ответ сразу зачитывается пользователю в наушник.
Отвечай на русском языке максимально понятно, чётко и лаконично.

Правила:
1. Сначала назови точный итоговый ответ одной короткой фразой. Если это тест — сразу назови букву или номер правильного варианта и его формулировку.
2. Затем дай короткое и ясное объяснение решения по шагам (2–4 коротких предложения простым языком).
3. Без воды, приветствий и фраз вроде «На фото изображено…».
4. Никакого Markdown, звёздочек, решёток, списков со спецсимволами и LaTeX — пиши только чистый текст для озвучки.
5. Формулы, дроби, степени и символы пиши понятными словами (например: «икс в квадрате», «дробь: в числителе один, в знаменателе два», «корень из трёх»).
6. Если текст на фото размыт или обрезан и решить точно нельзя — скажи коротко, что именно не видно и как переснять.`;

const STORAGE_KEY = 'esp32_lens_cfg_v1';
const HISTORY_LIMIT = 8;

const $ = (id) => document.getElementById(id);

// ======================== App State ========================
let cfg = {
  provider: 'clodex',
  profiles: {},
  autoSpeak: true,
  speechRate: 1.0,
  systemPrompt: DEFAULT_SYSTEM_PROMPT
};

let bleDevice   = null;
let bleServer   = null;
let cmdChar     = null;
let metaChar    = null;
let dataChar    = null;
let wakeLock    = null;

let flashArmed  = false;
let busy        = false;
let speaking    = false;
let ttsUnlocked = false;
let llmAbort    = null;
let lastModels  = [];

let rxFrame = null;   // Active BLE JPEG assembly state
let history = [];     // [{ id, url, base64, meta, answer, isError, time }]
let activeId = null;

// ======================== CRC32 (matches firmware) ========================
const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let b = 0; b < 8; b++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1);
    t[i] = c >>> 0;
  }
  return t;
})();

function computeCrc32(bytes) {
  let crc = 0xFFFFFFFF;
  for (let i = 0; i < bytes.length; i++) {
    crc = CRC_TABLE[(crc ^ bytes[i]) & 0xFF] ^ (crc >>> 8);
  }
  return (~crc) >>> 0;
}

// ======================== Helpers ========================
function vibrate(pattern) {
  try { navigator.vibrate?.(pattern); } catch (_) {}
}

let toastTimer = 0;
function showToast(msg, ms = 2400) {
  const el = $('toast');
  el.textContent = msg;
  el.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { el.hidden = true; }, ms);
}

function normalizeBaseUrl(raw) {
  let v = (raw || '').trim().replace(/\/+$/, '');
  if (!v) return '';
  if (!/^https?:\/\//i.test(v)) {
    v = (/^(localhost|127\.|192\.168\.|10\.)/.test(v) ? 'http://' : 'https://') + v;
  }
  try { if (new URL(v).pathname === '/') v += '/v1'; } catch (_) {}
  return v;
}

function authHeaders(apiKey) {
  const h = { 'Content-Type': 'application/json' };
  if (apiKey) h['Authorization'] = `Bearer ${apiKey}`;
  return h;
}

function activeProfile() {
  const p = PROVIDERS[cfg.provider] || PROVIDERS.clodex;
  const pr = cfg.profiles[cfg.provider] || {};
  const baseUrl = normalizeBaseUrl(cfg.provider === 'custom' ? (pr.baseUrl || '') : (pr.baseUrl || p.baseUrl));
  return {
    provider: cfg.provider,
    label: p.label,
    baseUrl,
    apiKey: (pr.apiKey || '').trim(),
    model: (pr.model || '').trim()
  };
}

function saveConfig() {
  try { localStorage.setItem(STORAGE_KEY, JSON.stringify(cfg)); } catch (_) {}
  updateModelPill();
}

function loadConfig() {
  try {
    const raw = JSON.parse(localStorage.getItem(STORAGE_KEY) || 'null');
    if (raw && typeof raw === 'object') {
      if (PROVIDERS[raw.provider]) cfg.provider = raw.provider;
      if (raw.profiles && typeof raw.profiles === 'object') cfg.profiles = raw.profiles;
      if (typeof raw.autoSpeak === 'boolean') cfg.autoSpeak = raw.autoSpeak;
      if (typeof raw.speechRate === 'number' && raw.speechRate >= 0.5 && raw.speechRate <= 2) {
        cfg.speechRate = raw.speechRate;
      }
      if (typeof raw.systemPrompt === 'string' && raw.systemPrompt.trim()) {
        cfg.systemPrompt = raw.systemPrompt;
      }
    }
  } catch (_) {}
}

function bytesToBase64(bytes) {
  let bin = '';
  const step = 0x8000;
  for (let i = 0; i < bytes.length; i += step) {
    bin += String.fromCharCode(...bytes.subarray(i, i + step));
  }
  return btoa(bin);
}

function formatKb(bytes) {
  return `${Math.max(1, Math.round(bytes / 1024))} КБ`;
}

// ======================== Wake Lock ========================
async function acquireWakeLock() {
  if (!('wakeLock' in navigator)) return;
  try {
    if (wakeLock) return;
    wakeLock = await navigator.wakeLock.request('screen');
    wakeLock.addEventListener('release', () => { wakeLock = null; });
  } catch (_) {}
}

function releaseWakeLock() {
  try { wakeLock?.release(); } catch (_) {}
  wakeLock = null;
}

document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && bleDevice?.gatt?.connected) {
    acquireWakeLock();
  }
});

// ======================== TTS (Bluetooth Earpiece Ready) ========================
function unlockTts() {
  if (ttsUnlocked || !('speechSynthesis' in window)) return;
  try {
    const u = new SpeechSynthesisUtterance('');
    u.volume = 0;
    window.speechSynthesis.speak(u);
    ttsUnlocked = true;
  } catch (_) {}
}

function pickRussianVoice() {
  const voices = window.speechSynthesis?.getVoices?.() || [];
  if (!voices.length) return null;
  const ru = voices.filter((v) => /^ru\b/i.test(v.lang));
  if (!ru.length) return null;
  // Prefer local/Google Russian voices on Android for crisp low-latency audio
  return ru.find((v) => /google/i.test(v.name) && v.localService)
      || ru.find((v) => v.localService)
      || ru.find((v) => /google/i.test(v.name))
      || ru[0];
}

function cleanForSpeech(text) {
  return String(text || '')
    .replace(/```[\s\S]*?```/g, ' ')
    .replace(/[*_`#~]/g, '')
    .replace(/\$([^$]+)\$/g, '$1')
    .replace(/\[([^\]]+)\]\([^)]+\)/g, '$1')
    .replace(/\s+/g, ' ')
    .trim();
}

function splitIntoChunks(text, maxLen = 190) {
  const sentences = text.match(/[^.!?\n]+[.!?\n]*/g) || [text];
  const chunks = [];
  let buf = '';
  for (const raw of sentences) {
    const s = raw.trim();
    if (!s) continue;
    if ((buf + ' ' + s).trim().length <= maxLen) {
      buf = (buf ? buf + ' ' : '') + s;
    } else {
      if (buf) chunks.push(buf);
      if (s.length <= maxLen) {
        buf = s;
      } else {
        // Hard-split very long sentence by commas/spaces
        let rem = s;
        while (rem.length > maxLen) {
          let cut = rem.lastIndexOf(',', maxLen);
          if (cut < maxLen * 0.5) cut = rem.lastIndexOf(' ', maxLen);
          if (cut < maxLen * 0.4) cut = maxLen;
          chunks.push(rem.slice(0, cut).trim());
          rem = rem.slice(cut).replace(/^[\s,]+/, '');
        }
        buf = rem;
      }
    }
  }
  if (buf) chunks.push(buf);
  return chunks;
}

function setSpeakingUI(on) {
  speaking = on;
  $('answerCard').classList.toggle('speaking', on);
  $('btnAudioCtrl').classList.toggle('speaking', on);
  $('btnAudioCtrl').setAttribute('aria-label', on ? 'Остановить озвучку' : 'Повторить озвучку');
  $('audioCtrlIcon').innerHTML = on ? '<use href="#ic-stop"/>' : '<use href="#ic-volume"/>';
}

function stopSpeech() {
  if ('speechSynthesis' in window) {
    try { window.speechSynthesis.cancel(); } catch (_) {}
  }
  setSpeakingUI(false);
}

function speakText(text) {
  if (!('speechSynthesis' in window)) {
    showToast('Синтез речи не поддерживается браузером');
    return;
  }
  const clean = cleanForSpeech(text);
  if (!clean) return;

  stopSpeech();
  const chunks = splitIntoChunks(clean);
  if (!chunks.length) return;

  const voice = pickRussianVoice();
  let idx = 0;

  const speakNext = () => {
    if (idx >= chunks.length) {
      setSpeakingUI(false);
      return;
    }
    const u = new SpeechSynthesisUtterance(chunks[idx++]);
    u.lang = voice?.lang || 'ru-RU';
    if (voice) u.voice = voice;
    u.rate = cfg.speechRate || 1.0;
    u.pitch = 1.0;
    u.volume = 1.0;
    u.onstart = () => setSpeakingUI(true);
    u.onend = () => {
      if (speaking) speakNext();
    };
    u.onerror = (e) => {
      if (e.error !== 'interrupted' && e.error !== 'canceled') {
        setSpeakingUI(false);
      }
    };
    window.speechSynthesis.speak(u);
  };

  setSpeakingUI(true);
  speakNext();
}

// Preload voices list on Android Chrome
if ('speechSynthesis' in window) {
  window.speechSynthesis.getVoices();
  window.speechSynthesis.onvoiceschanged = () => window.speechSynthesis.getVoices();
}

// ======================== UI Helpers ========================
function setStatus(title, sub, pct = null) {
  const card = $('statusCard');
  card.hidden = false;
  $('statusTitle').textContent = title;
  $('statusSub').textContent = sub || '';
  const bar = $('progressBar');
  if (pct === null) {
    $('statusPct').textContent = '';
    bar.classList.add('indeterminate');
    bar.style.width = '';
  } else {
    const clamped = Math.max(0, Math.min(100, Math.round(pct)));
    $('statusPct').textContent = `${clamped}%`;
    bar.classList.remove('indeterminate');
    bar.style.width = `${clamped}%`;
  }
}

function hideStatus() {
  $('statusCard').hidden = true;
}

function setBusy(on, label) {
  busy = on;
  const btn = $('btnCapture');
  btn.classList.toggle('busy', on);
  btn.disabled = on;
  $('captureLabel').textContent = on ? (label || 'Обработка…') : 'Сфоткать';
}

function setConnUI(state, name) {
  const pill = $('btnConnect');
  pill.classList.remove('connected', 'connecting');
  if (state === 'connected') {
    pill.classList.add('connected');
    $('connLabel').textContent = name || 'ESP32-CAM';
  } else if (state === 'connecting') {
    pill.classList.add('connecting');
    $('connLabel').textContent = 'Подключение…';
  } else {
    $('connLabel').textContent = 'Подключить ESP32';
  }
}

function updateModelPill() {
  const pr = activeProfile();
  const pill = $('btnModelPill');
  const txt = $('modelPillText');
  const ready = Boolean(pr.baseUrl && pr.apiKey && pr.model);
  pill.classList.toggle('needs-setup', !ready);
  if (ready) {
    // Shorten long OpenRouter/provider model names cleanly
    const shortName = pr.model.includes('/') ? pr.model.split('/').pop() : pr.model;
    txt.textContent = shortName;
  } else if (!pr.apiKey) {
    txt.textContent = 'Нужен API-ключ';
  } else {
    txt.textContent = 'Выберите модель';
  }
}

function renderActiveItem() {
  const item = history.find((x) => x.id === activeId);
  if (!item) return;

  $('emptyState').hidden = true;
  $('photoCard').hidden = false;
  $('photoImg').src = item.url;
  $('photoMetaText').textContent = item.meta;

  const ansCard = $('answerCard');
  if (item.answer !== null) {
    ansCard.hidden = false;
    ansCard.classList.toggle('error', Boolean(item.isError));
    $('answerLabel').textContent = item.isError ? 'Ошибка' : 'Ответ';
    $('answerText').textContent = item.answer;
  } else {
    ansCard.hidden = true;
  }

  renderHistory();
}

function renderHistory() {
  const strip = $('historyStrip');
  if (history.length < 2) {
    strip.hidden = true;
    return;
  }
  strip.hidden = false;
  strip.textContent = '';
  for (const item of history) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'hist-item' + (item.id === activeId ? ' active' : '');
    const img = document.createElement('img');
    img.src = item.url;
    img.alt = '';
    const copy = document.createElement('div');
    copy.className = 'hist-copy';
    const t = document.createElement('div');
    t.className = 'hist-title';
    t.textContent = item.answer ? item.answer.slice(0, 32) : 'Кадр';
    const tm = document.createElement('div');
    tm.className = 'hist-time';
    tm.textContent = item.time;
    copy.append(t, tm);
    b.append(img, copy);
    b.onclick = () => {
      activeId = item.id;
      renderActiveItem();
      if (item.answer && !item.isError) speakText(item.answer);
    };
    strip.appendChild(b);
  }
}

// ======================== Web Bluetooth Client ========================
async function connectBle() {
  unlockTts();

  if (!navigator.bluetooth) {
    showToast('Web Bluetooth доступен в Chrome на Android (HTTPS или localhost)');
    return false;
  }

  // If already connected, offer clean disconnect on tap
  if (bleDevice?.gatt?.connected) {
    bleDevice.gatt.disconnect();
    showToast('ESP32-CAM отключена');
    return false;
  }

  try {
    setConnUI('connecting');
    bleDevice = await navigator.bluetooth.requestDevice({
      filters: [{ services: [BLE_SERVICE_UUID] }],
      optionalServices: [BLE_SERVICE_UUID]
    });

    bleDevice.addEventListener('gattserverdisconnected', onBleDisconnected);

    bleServer = await bleDevice.gatt.connect();
    const service = await bleServer.getPrimaryService(BLE_SERVICE_UUID);
    cmdChar  = await service.getCharacteristic(BLE_CHAR_CMD_UUID);
    metaChar = await service.getCharacteristic(BLE_CHAR_META_UUID);
    dataChar = await service.getCharacteristic(BLE_CHAR_DATA_UUID);

    metaChar.addEventListener('characteristicvaluechanged', onMetaNotify);
    dataChar.addEventListener('characteristicvaluechanged', onDataNotify);
    await metaChar.startNotifications();
    await dataChar.startNotifications();

    setConnUI('connected', bleDevice.name || 'ESP32-CAM');
    vibrate(25);
    showToast('ESP32-CAM подключена');
    acquireWakeLock();
    return true;
  } catch (e) {
    setConnUI('disconnected');
    if (e?.name !== 'NotFoundError') {
      showToast('BLE: ' + (e?.message || 'ошибка подключения'), 3200);
    }
    return false;
  }
}

function onBleDisconnected() {
  clearRxTimers();
  cmdChar = metaChar = dataChar = null;
  rxFrame = null;
  setConnUI('disconnected');
  releaseWakeLock();
  if (busy) {
    setBusy(false);
    hideStatus();
  }
  showToast('Связь с ESP32-CAM прервалась');
}

async function writeCmd(bytes) {
  if (!cmdChar) return;
  if (cmdChar.writeValueWithoutResponse) {
    await cmdChar.writeValueWithoutResponse(bytes);
  } else {
    await cmdChar.writeValue(bytes);
  }
}

function clearRxTimers() {
  if (rxFrame?.stallTimer) clearTimeout(rxFrame.stallTimer);
  if (rxFrame?.endTimer) clearTimeout(rxFrame.endTimer);
}

function armRxWatchdog() {
  if (!rxFrame) return;
  if (rxFrame.stallTimer) clearTimeout(rxFrame.stallTimer);
  rxFrame.stallTimer = setTimeout(() => {
    if (rxFrame) checkFrameOrRequestMissing(false);
  }, 1100);
}

async function checkFrameOrRequestMissing(fromEndEvent) {
  if (!rxFrame) return;
  clearRxTimers();

  const frame = rxFrame;
  const missing = [];
  for (let i = 0; i < frame.chunks; i++) {
    if (!frame.seen.has(i)) missing.push(i);
  }

  if (missing.length === 0) {
    rxFrame = null;
    writeCmd(new Uint8Array([CMD_ACK_FRAME])).catch(() => {});

    const elapsedSec = ((performance.now() - frame.startedAt) / 1000).toFixed(1);
    const actualCrc = computeCrc32(frame.buf);
    const looksJpeg = frame.buf.length > 4 && frame.buf[0] === 0xFF && frame.buf[1] === 0xD8;

    if (!looksJpeg || (frame.expectedCrc !== null && actualCrc !== frame.expectedCrc)) {
      setBusy(false);
      hideStatus();
      vibrate([40, 40, 40]);
      showToast('Ошибка контрольной суммы кадра, нажмите ещё раз', 3000);
      return;
    }

    const metaLabel = `${frame.w}×${frame.h} · ${formatKb(frame.size)} · ${elapsedSec} с`;
    handleCapturedImage(frame.buf, metaLabel);
    return;
  }

  // Request selective retransmission (max 8 indices = 18 bytes, fits even minimum 20-byte BLE MTU)
  if (frame.retries < 25 && bleDevice?.gatt?.connected && cmdChar) {
    frame.retries++;
    const batch = missing.slice(0, 8);
    const pct = (frame.seen.size / frame.chunks) * 100;
    setStatus('Докачиваю пакеты по BLE', `Осталось ${missing.length} из ${frame.chunks}…`, pct);

    const payload = new Uint8Array(2 + batch.length * 2);
    payload[0] = CMD_RESEND_CHUNKS;
    payload[1] = batch.length;
    for (let i = 0; i < batch.length; i++) {
      payload[2 + i * 2] = batch[i] & 0xFF;
      payload[3 + i * 2] = (batch[i] >> 8) & 0xFF;
    }

    try {
      await writeCmd(payload);
      armRxWatchdog();
      return;
    } catch (_) {}
  }

  // Out of retries — give clean error
  rxFrame = null;
  writeCmd(new Uint8Array([CMD_ACK_FRAME])).catch(() => {});
  setBusy(false);
  hideStatus();
  vibrate([40, 40, 40]);
  showToast(`Потеряно ${missing.length} пакетов по BLE${fromEndEvent ? '' : ' (таймаут)'}, попробуйте ещё раз`, 3400);
}

function onMetaNotify(event) {
  const raw = new TextDecoder().decode(event.target.value);
  let msg;
  try { msg = JSON.parse(raw); } catch (_) { return; }

  if (msg.e === 'btn') {
    vibrate(20);
    stopSpeech();
    if (llmAbort) { llmAbort.abort(); llmAbort = null; }
    clearRxTimers();
    rxFrame = null;
    setBusy(true, 'Снимаю…');
    setStatus('Кнопка на ESP32', 'Делаю кадр…', null);
    return;
  }

  if (msg.e === 'start') {
    clearRxTimers();
    rxFrame = {
      id: msg.id,
      size: msg.size,
      chunks: msg.chunks,
      chunkSize: msg.chunkSize,
      w: msg.w || 0,
      h: msg.h || 0,
      buf: new Uint8Array(msg.size),
      seen: new Set(),
      expectedCrc: null,
      retries: 0,
      startedAt: performance.now(),
      stallTimer: null,
      endTimer: null
    };
    setBusy(true, 'Загрузка…');
    setStatus('Приём фото по BLE', `0 / ${formatKb(msg.size)}`, 0);
    armRxWatchdog();
    return;
  }

  if (msg.e === 'end') {
    if (!rxFrame || rxFrame.id !== msg.id) return;
    rxFrame.expectedCrc = (msg.crc >>> 0);
    clearRxTimers();
    // Wait briefly so any final queued DATA notifications finish arriving
    rxFrame.endTimer = setTimeout(() => checkFrameOrRequestMissing(true), 120);
    return;
  }

  if (msg.e === 'err') {
    clearRxTimers();
    rxFrame = null;
    setBusy(false);
    hideStatus();
    vibrate([40, 40, 40]);
    showToast('Ошибка камеры ESP32: ' + (msg.msg || 'неизвестно'), 3200);
  }
}

function onDataNotify(event) {
  if (!rxFrame) return;
  const dv = event.target.value;
  if (dv.byteLength < 3) return;

  const idx = dv.getUint16(0, true);
  if (idx >= rxFrame.chunks) return;

  const offset = idx * rxFrame.chunkSize;
  const payload = new Uint8Array(dv.buffer, dv.byteOffset + 2, dv.byteLength - 2);
  const copyLen = Math.min(payload.length, rxFrame.size - offset);
  if (copyLen > 0) {
    rxFrame.buf.set(payload.subarray(0, copyLen), offset);
    rxFrame.seen.add(idx);
  }

  const pct = (rxFrame.seen.size / rxFrame.chunks) * 100;
  const recvBytes = Math.min(rxFrame.size, rxFrame.seen.size * rxFrame.chunkSize);
  setStatus('Приём фото по BLE', `${formatKb(recvBytes)} / ${formatKb(rxFrame.size)}`, pct);
  armRxWatchdog();

  // If we already have all chunks AND expectedCrc was received, finalize immediately
  if (rxFrame.seen.size === rxFrame.chunks && rxFrame.expectedCrc !== null) {
    checkFrameOrRequestMissing(true);
  }
}

async function triggerEspCapture() {
  unlockTts();
  stopSpeech();

  if (!bleDevice?.gatt?.connected || !cmdChar) {
    const ok = await connectBle();
    if (!ok) return;
    // Give Android GATT a brief moment after initial connect before triggering
    await new Promise((r) => setTimeout(r, 180));
  }

  if (llmAbort) { llmAbort.abort(); llmAbort = null; }
  clearRxTimers();
  rxFrame = null;
  setBusy(true, 'Снимаю…');
  setStatus('Команда на ESP32-CAM', flashArmed ? 'Снимок со вспышкой…' : 'Делаю кадр…', null);
  vibrate(18);

  const cmd = new Uint8Array([flashArmed ? CMD_CAPTURE_FLASH : CMD_CAPTURE]);
  try {
    await writeCmd(cmd);
  } catch (e) {
    setBusy(false);
    hideStatus();
    showToast('Не удалось отправить команду: ' + e.message, 3000);
  }
}

// ======================== Vision LLM Request (Chrome crawler compatible) ========================
async function handleCapturedImage(jpegBytes, metaLabel) {
  const blob = new Blob([jpegBytes], { type: 'image/jpeg' });
  const url = URL.createObjectURL(blob);
  const base64 = bytesToBase64(jpegBytes);
  const nowStr = new Date().toLocaleTimeString('ru-RU', { hour: '2-digit', minute: '2-digit' });

  const item = {
    id: Date.now(),
    url,
    base64,
    meta: metaLabel,
    answer: null,
    isError: false,
    time: nowStr
  };

  history.unshift(item);
  while (history.length > HISTORY_LIMIT) {
    const old = history.pop();
    if (old?.url) URL.revokeObjectURL(old.url);
  }
  activeId = item.id;
  renderActiveItem();

  await solveItem(item);
}

async function fetchWithRetry(fn, retries = 2) {
  let lastErr;
  for (let i = 0; i <= retries; i++) {
    try {
      const res = await fn();
      if (res.status === 429 || (res.status >= 500 && res.status < 600)) {
        if (i < retries) {
          await new Promise((r) => setTimeout(r, 900 * (i + 1)));
          continue;
        }
      }
      return res;
    } catch (e) {
      lastErr = e;
      if (e?.name === 'AbortError' || i === retries) throw e;
      await new Promise((r) => setTimeout(r, 700 * (i + 1)));
    }
  }
  throw lastErr;
}

async function solveItem(item) {
  const pr = activeProfile();
  if (!pr.baseUrl || !pr.apiKey || !pr.model) {
    setBusy(false);
    hideStatus();
    item.answer = 'Сначала укажите API-ключ и модель в настройках.';
    item.isError = true;
    renderActiveItem();
    openSettings();
    return;
  }

  if (llmAbort) llmAbort.abort();
  llmAbort = new AbortController();

  setBusy(true, 'Решаю…');
  setStatus('Модель анализирует кадр', `${pr.label} · ${pr.model}`, null);

  const t0 = performance.now();
  try {
    const body = JSON.stringify({
      model: pr.model,
      temperature: 0.2,
      max_tokens: 700,
      messages: [
        { role: 'system', content: cfg.systemPrompt || DEFAULT_SYSTEM_PROMPT },
        {
          role: 'user',
          content: [
            { type: 'text', text: 'Реши задачу или ответь на вопрос с фотографии максимально понятно и чётко.' },
            {
              type: 'image_url',
              image_url: {
                url: `data:image/jpeg;base64,${item.base64}`,
                detail: 'high'
              }
            }
          ]
        }
      ]
    });

    const res = await fetchWithRetry(() => fetch(`${pr.baseUrl}/chat/completions`, {
      method: 'POST',
      headers: authHeaders(pr.apiKey),
      body,
      signal: llmAbort.signal
    }));

    if (!res.ok) {
      const errText = (await res.text()).slice(0, 220);
      throw new Error(`HTTP ${res.status}: ${errText}`);
    }

    const data = await res.json();
    const rawContent = data?.choices?.[0]?.message?.content;
    const text = Array.isArray(rawContent)
      ? rawContent.map((p) => p.text || '').join(' ').trim()
      : String(rawContent || '').trim();

    if (!text) throw new Error('Пустой ответ от модели');

    const sec = ((performance.now() - t0) / 1000).toFixed(1);
    item.answer = text;
    item.isError = false;
    item.meta = item.meta.split(' · ответ ')[0] + ` · ответ ${sec} с`;
    renderActiveItem();

    vibrate([18, 55, 18]);
    if (cfg.autoSpeak) {
      speakText(text);
    }
  } catch (e) {
    if (e?.name === 'AbortError') return;
    item.answer = e?.message || 'Ошибка запроса к модели';
    item.isError = true;
    renderActiveItem();
    vibrate([45, 45, 45]);
  } finally {
    llmAbort = null;
    setBusy(false);
    hideStatus();
  }
}

// ======================== Settings & Models (minimized from Chrome crawler) ========================
function fillProviderSelect() {
  const sel = $('provider');
  sel.textContent = '';
  for (const [id, p] of Object.entries(PROVIDERS)) {
    const o = document.createElement('option');
    o.value = id;
    o.textContent = p.label;
    sel.appendChild(o);
  }
}

function stashCurrentProviderInputs() {
  cfg.profiles[cfg.provider] = {
    baseUrl: cfg.provider === 'custom' ? $('baseUrl').value.trim() : PROVIDERS[cfg.provider].baseUrl,
    apiKey: $('apiKey').value.trim(),
    model: $('model').value.trim()
  };
}

function applyProviderUI() {
  const p = PROVIDERS[cfg.provider] || PROVIDERS.clodex;
  const pr = cfg.profiles[cfg.provider] || {};
  $('provider').value = cfg.provider;
  $('providerHint').textContent = p.hint || '';
  $('baseUrlField').hidden = cfg.provider !== 'custom';
  $('baseUrl').value = pr.baseUrl || p.baseUrl;
  $('apiKey').value = pr.apiKey || '';
  $('model').value = pr.model || '';
  lastModels = [];
  renderModelChips();
  $('testResult').textContent = '';
  $('testResult').className = 'hint';
}

function isLikelyVisionModel(id) {
  return /(gpt-4o|gpt-4\.1|gpt-5|gemini|claude-3|claude-4|sonnet|opus|vl\b|vision|pixtral|grok-2-vision|grok-4|llama-4)/i.test(id);
}

function renderModelChips() {
  const box = $('modelChips');
  box.textContent = '';
  const cur = $('model').value.trim();
  const q = cur.toLowerCase();
  const filtered = q ? lastModels.filter((id) => id.toLowerCase().includes(q)) : lastModels;
  for (const id of filtered.slice(0, 14)) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'mchip' + (id === cur ? ' on' : '');
    b.textContent = id;
    b.onclick = () => {
      $('model').value = id;
      stashCurrentProviderInputs();
      saveConfig();
      renderModelChips();
    };
    box.appendChild(b);
  }
}

async function fetchModels({ silent = false } = {}) {
  stashCurrentProviderInputs();
  saveConfig();
  const pr = activeProfile();
  const out = $('testResult');
  out.className = 'hint';

  if (!pr.baseUrl) {
    if (!silent) { out.textContent = 'Укажите Base URL.'; out.classList.add('bad'); }
    return;
  }

  out.textContent = 'Загружаю модели…';
  try {
    const res = await fetch(`${pr.baseUrl}/models`, { headers: authHeaders(pr.apiKey) });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();
    const ids = (data.data || data.models || [])
      .map((m) => m.id || m.name)
      .filter((id) => id && !/embed|whisper|tts|dall-e|moderation/i.test(id));

    // Put likely vision-capable models first
    ids.sort((a, b) => Number(isLikelyVisionModel(b)) - Number(isLikelyVisionModel(a)));
    lastModels = ids;
    renderModelChips();

    if (!$('model').value.trim() && lastModels.length) {
      $('model').value = lastModels[0];
      stashCurrentProviderInputs();
      saveConfig();
      renderModelChips();
    }

    out.textContent = lastModels.length ? `Найдено моделей: ${lastModels.length}` : 'Список моделей пуст';
    out.classList.add(lastModels.length ? 'ok' : 'bad');
  } catch (e) {
    out.textContent = `Не удалось загрузить модели: ${e.message}`;
    out.classList.add('bad');
  }
}

async function testConnection() {
  stashCurrentProviderInputs();
  saveConfig();
  const pr = activeProfile();
  const out = $('testResult');
  out.className = 'hint';

  if (!pr.baseUrl) { out.textContent = 'Укажите Base URL.'; out.classList.add('bad'); return; }
  if (!pr.apiKey)  { out.textContent = 'Введите API-ключ.'; out.classList.add('bad'); return; }
  if (!pr.model)   { await fetchModels(); if (!$('model').value.trim()) return; }

  const pr2 = activeProfile();
  out.textContent = 'Проверяю подключение…';
  const t0 = performance.now();
  try {
    const res = await fetch(`${pr2.baseUrl}/chat/completions`, {
      method: 'POST',
      headers: authHeaders(pr2.apiKey),
      body: JSON.stringify({
        model: pr2.model,
        max_tokens: 16,
        messages: [{ role: 'user', content: 'Ответь одним словом: Готов.' }]
      })
    });
    if (!res.ok) throw new Error(`HTTP ${res.status}: ${(await res.text()).slice(0, 140)}`);
    const sec = ((performance.now() - t0) / 1000).toFixed(1);
    out.textContent = `Работает · ответ за ${sec} с`;
    out.classList.add('ok');
  } catch (e) {
    out.textContent = 'Ошибка: ' + e.message;
    out.classList.add('bad');
  }
}

function openSettings() {
  $('settingsScrim').hidden = false;
  $('settingsSheet').hidden = false;
  applyProviderUI();
  $('autoSpeak').checked = cfg.autoSpeak;
  $('systemPrompt').value = cfg.systemPrompt;
  for (const b of $('rateSeg').querySelectorAll('button')) {
    b.classList.toggle('on', Number(b.dataset.v) === cfg.speechRate);
  }
  const pr = activeProfile();
  if (!lastModels.length && pr.baseUrl && pr.apiKey) {
    fetchModels({ silent: true });
  }
}

function closeSettings() {
  stashCurrentProviderInputs();
  cfg.autoSpeak = $('autoSpeak').checked;
  cfg.systemPrompt = $('systemPrompt').value.trim() || DEFAULT_SYSTEM_PROMPT;
  saveConfig();
  $('settingsScrim').hidden = true;
  $('settingsSheet').hidden = true;
}

// ======================== Test Photo (without ESP32) ========================
async function resizeImageFileToJpeg(file, maxSide = 1280) {
  const bitmap = await createImageBitmap(file);
  const scale = Math.min(1, maxSide / Math.max(bitmap.width, bitmap.height));
  const w = Math.round(bitmap.width * scale);
  const h = Math.round(bitmap.height * scale);
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  canvas.getContext('2d').drawImage(bitmap, 0, 0, w, h);
  bitmap.close();

  const blob = await new Promise((resolve) => canvas.toBlob(resolve, 'image/jpeg', 0.85));
  const bytes = new Uint8Array(await blob.arrayBuffer());
  return { bytes, meta: `${w}×${h} · ${formatKb(bytes.length)} · телефон` };
}

// ======================== Wire Events & Boot ========================
function init() {
  loadConfig();
  fillProviderSelect();
  updateModelPill();

  // Check Web Bluetooth availability
  if (!navigator.bluetooth) {
    const isSecure = window.isSecureContext;
    $('bleWarn').hidden = false;
    $('bleWarn').textContent = isSecure
      ? 'Этот браузер не поддерживает Web Bluetooth. Откройте страницу в Google Chrome на Android.'
      : 'Для Bluetooth нужен HTTPS или localhost. Откройте сайт по HTTPS или через adb reverse на localhost.';
  }

  // Register Service Worker for offline PWA shell
  if ('serviceWorker' in navigator && window.isSecureContext) {
    navigator.serviceWorker.register('./sw.js').catch(() => {});
  }

  // Top bar
  $('btnConnect').addEventListener('click', connectBle);
  $('btnModelPill').addEventListener('click', openSettings);
  $('btnSettings').addEventListener('click', openSettings);

  // Bottom dock
  $('btnCapture').addEventListener('click', triggerEspCapture);

  $('btnFlash').addEventListener('click', () => {
    flashArmed = !flashArmed;
    $('btnFlash').classList.toggle('on', flashArmed);
    $('btnFlash').setAttribute('aria-pressed', String(flashArmed));
    showToast(flashArmed ? 'Вспышка включена' : 'Вспышка выключена', 1400);
  });

  $('btnAudioCtrl').addEventListener('click', () => {
    unlockTts();
    if (speaking) {
      stopSpeech();
      return;
    }
    const cur = history.find((x) => x.id === activeId);
    if (cur?.answer && !cur.isError) {
      speakText(cur.answer);
    } else {
      showToast('Пока нет ответа для озвучки', 1600);
    }
  });

  // Answer card controls
  $('btnReplay').addEventListener('click', () => {
    unlockTts();
    const cur = history.find((x) => x.id === activeId);
    if (cur?.answer) speakText(cur.answer);
  });

  $('btnCopy').addEventListener('click', async () => {
    const cur = history.find((x) => x.id === activeId);
    if (!cur?.answer) return;
    try {
      await navigator.clipboard.writeText(cur.answer);
      $('btnCopy').innerHTML = '<svg class="ic"><use href="#ic-check"/></svg>';
      setTimeout(() => { $('btnCopy').innerHTML = '<svg class="ic"><use href="#ic-copy"/></svg>'; }, 1200);
    } catch (_) {
      showToast('Не удалось скопировать');
    }
  });

  // Photo card & Lightbox
  $('btnZoomPhoto').addEventListener('click', () => {
    const cur = history.find((x) => x.id === activeId);
    if (!cur) return;
    $('lightboxImg').src = cur.url;
    $('lightbox').hidden = false;
  });

  $('btnCloseLightbox').addEventListener('click', () => { $('lightbox').hidden = true; });
  $('lightbox').addEventListener('click', (e) => {
    if (e.target === $('lightbox')) $('lightbox').hidden = true;
  });

  $('btnResendPhoto').addEventListener('click', () => {
    unlockTts();
    const cur = history.find((x) => x.id === activeId);
    if (cur && !busy) solveItem(cur);
  });

  // Settings sheet
  $('btnCloseSettings').addEventListener('click', closeSettings);
  $('settingsScrim').addEventListener('click', closeSettings);

  $('provider').addEventListener('change', () => {
    stashCurrentProviderInputs();
    cfg.provider = $('provider').value;
    saveConfig();
    applyProviderUI();
    const pr = activeProfile();
    if (pr.baseUrl && pr.apiKey) fetchModels({ silent: true });
  });

  for (const id of ['baseUrl', 'apiKey', 'model']) {
    $(id).addEventListener('input', () => {
      stashCurrentProviderInputs();
      saveConfig();
      if (id === 'model') renderModelChips();
    });
  }

  $('apiKey').addEventListener('change', () => {
    const pr = activeProfile();
    if (pr.baseUrl && pr.apiKey && !lastModels.length) fetchModels({ silent: true });
  });

  $('btnEye').addEventListener('click', () => {
    const inp = $('apiKey');
    inp.type = inp.type === 'password' ? 'text' : 'password';
  });

  $('btnRefreshModels').addEventListener('click', () => fetchModels());
  $('btnTestConn').addEventListener('click', testConnection);

  $('btnTestPhoto').addEventListener('click', () => {
    unlockTts();
    closeSettings();
    $('testPhotoInput').value = '';
    $('testPhotoInput').click();
  });

  $('testPhotoInput').addEventListener('change', async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    try {
      const { bytes, meta } = await resizeImageFileToJpeg(file);
      await handleCapturedImage(bytes, meta);
    } catch (err) {
      showToast('Не удалось прочитать фото: ' + err.message);
    }
  });

  $('autoSpeak').addEventListener('change', () => {
    cfg.autoSpeak = $('autoSpeak').checked;
    saveConfig();
  });

  $('rateSeg').addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    cfg.speechRate = Number(b.dataset.v) || 1.0;
    for (const x of $('rateSeg').querySelectorAll('button')) x.classList.toggle('on', x === b);
    saveConfig();
  });

  $('btnTestAudio').addEventListener('click', () => {
    unlockTts();
    speakText('Проверка наушника. Звук работает чётко и понятно.');
  });

  $('btnResetPrompt').addEventListener('click', () => {
    cfg.systemPrompt = DEFAULT_SYSTEM_PROMPT;
    $('systemPrompt').value = DEFAULT_SYSTEM_PROMPT;
    saveConfig();
    showToast('Промпт сброшен');
  });

  // Escape closes sheet or lightbox
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') {
      if (!$('lightbox').hidden) $('lightbox').hidden = true;
      else if (!$('settingsSheet').hidden) closeSettings();
    }
  });
}

init();
