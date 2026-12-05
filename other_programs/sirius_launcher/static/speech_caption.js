(() => {
  const bar = document.getElementById('speech-caption');
  const text = document.getElementById('speech-caption-text');
  if (!bar || !text) return;
  let lastText = null;
  let lastActive = false;

  async function poll() {
    try {
      const response = await fetch('/api/face/speech-now', {
        cache: 'no-store',
        signal: AbortSignal.timeout(2500),
      });
      if (!response.ok) throw new Error('speech state unavailable');
      const data = await response.json();
      const active = Boolean(data.active && data.text);
      if (active) {
        if (data.text !== lastText) {
          text.textContent = data.text;
          text.title = data.text;
          lastText = data.text;
        }
        bar.dataset.source = data.source || '';
        bar.hidden = false;
      } else {
        bar.hidden = true;
        lastText = null;
      }
      lastActive = active;
    } catch (_) {
      if (!lastActive) bar.hidden = true;
    }
  }

  poll();
  setInterval(poll, 700);
})();
