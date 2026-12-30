const scrollKeys = ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'PageUp', 'PageDown', 'Home', 'End', ' '];
let pressed: EventTarget | null = null;
addEventListener('pointerdown', (e) => { pressed = e.target; }, true);

function scrolls(e: KeyboardEvent) {
  if (!scrollKeys.includes(e.key)) return false;
  const horizontal = e.key === 'ArrowLeft' || e.key === 'ArrowRight';
  const from = e.target === document.body ? pressed : e.target;
  for (let el = from instanceof Element ? from : null; el && el !== document.body; el = el.parentElement) {
    const { overflowX, overflowY } = getComputedStyle(el);
    if (horizontal
      ? /auto|scroll/.test(overflowX) && el.scrollWidth > el.clientWidth
      : /auto|scroll/.test(overflowY) && el.scrollHeight > el.clientHeight) return true;
  }
  return false;
}

const TEXT = 'input:not([type=checkbox],[type=radio],[type=range]),textarea,[contenteditable="true"]';
const LAYER = '[role="menu"],[role="listbox"],[role="dialog"],dialog';
const APP_CHORDS = /^[songp\\]$/i;
const MAC = /Mac|iPhone|iPad/.test(navigator.platform);
export const ownWindow = !!window.orcaDesktop || matchMedia('(display-mode: standalone)').matches;

export const inLayer = (e: KeyboardEvent) => e.target instanceof Element && !!e.target.closest(LAYER);
export const inText = (e: KeyboardEvent) => e.target instanceof HTMLElement ? e.target.closest<HTMLElement>(TEXT) : null;

const ownsChord = (e: KeyboardEvent) => e.defaultPrevented || inLayer(e) || !!inText(e) && (!APP_CHORDS.test(e.key) || MAC && !e.metaKey);

export const ownsKeys = (e: KeyboardEvent) => (e.ctrlKey || e.metaKey) && !e.altKey ? ownsChord(e) :
  e.target instanceof Element && !!e.target.closest('input,select,textarea,[contenteditable="true"],[role="slider"],[role="menu"],[role="listbox"],[aria-haspopup="listbox"],[role="dialog"],dialog') || scrolls(e);

