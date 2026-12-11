import { connectOptions, keys, profile, projectPreset, write } from './protocol.mjs';

const connect = document.querySelector('#connect');
const colors = document.querySelector('#colors');
const status = document.querySelector('#status');
const slider = document.querySelector('#brightness');
const level = document.querySelector('#brightness-value');
const config = profile(projectPreset);
const labels = {red:'червоний', green:'зелений', blue:'синій'};
let device, characteristic, pending = false, sending = false, selectedColor = null;
const supported = window.isSecureContext && !!navigator.bluetooth;
function refresh(message) {
  const ready = !!characteristic && !!device?.gatt.connected;
  connect.textContent = ready ? 'Від’єднати плату' : 'Підключити плату';
  connect.disabled = !supported || pending;
  colors.disabled = !ready || sending;
  if (message) status.textContent = message;
}
function disconnected(event) {
  if (event.target !== device || device.gatt.connected) return;
  characteristic = undefined;
  selectedColor = null;
  refresh('Плату від’єднано.');
}
refresh(supported ? null : 'Bluetooth недоступний. Відкрийте сайт у Chrome на Android або комп’ютері з Bluetooth.');
connect.addEventListener('click', async () => {
  if (pending || !supported) return;
  if (device?.gatt.connected && characteristic) {
    characteristic = undefined;
    selectedColor = null;
    device.gatt.disconnect();
    refresh('Плату від’єднано.');
    return;
  }
  pending = true;
  refresh('Оберіть RGB_Strip у вікні Bluetooth.');
  try {
    const selected = await navigator.bluetooth.requestDevice(connectOptions(config));
    if (device !== selected) {
      device?.removeEventListener('gattserverdisconnected', disconnected);
      device = selected;
      device.addEventListener('gattserverdisconnected', disconnected);
    }
    const server = await device.gatt.connect();
    const service = await server.getPrimaryService(config.service);
    const match = await service.getCharacteristic(config.command);
    if (!device.gatt.connected) throw new Error('Disconnected');
    if (!match.properties.write && !match.properties.writeWithoutResponse) throw new Error('Not writable');
    characteristic = match;
    refresh('Підключено до RGB_Strip.');
  } catch (error) {
    characteristic = undefined;
    if (device?.gatt.connected) device.gatt.disconnect();
    refresh(error.name === 'NotFoundError'
      ? 'Плату не вибрано. Переконайтеся, що RGB_Strip увімкнено.'
      : 'Не вдалося підключитися. Від’єднайте старий застосунок і спробуйте ще раз.');
  } finally {
    pending = false;
    refresh();
  }
});
function brightness() {
  return Math.max(0, Math.min(100, Number(slider.value) || 0));
}
slider.addEventListener('input', () => {
  level.textContent = brightness() + '%';
});
slider.addEventListener('change', async () => {
  if (selectedColor) await sendColor(selectedColor);
});
colors.addEventListener('click', async (event) => {
  const key = event.target.closest('button')?.dataset.color;
  if (keys.includes(key)) await sendColor(key);
});
async function sendColor(key) {
  if (sending || !characteristic || !device?.gatt.connected) return;
  sending = true;
  const target = characteristic;
  const percent = brightness();
  const bytes = config.values[key].map(channel => Math.round(channel * percent / 100));
  refresh();
  try {
    await write(target, bytes);
    if (target === characteristic && device.gatt.connected) {
      selectedColor = key === 'off' ? null : key;
      refresh(key === 'off' ? 'Надіслано: вимкнути.' : 'Надіслано: ' + labels[key] + ' · ' + percent + '%.');
    }
  } catch {
    if (target === characteristic) refresh('Команду не надіслано. Спробуйте ще раз.');
  } finally {
    sending = false;
    refresh();
  }
}
