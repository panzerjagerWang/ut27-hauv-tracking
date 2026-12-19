// Theme switch, tooltips, looping clips that play only while visible, section highlight, copy button.
(() => {
  const root = document.documentElement;
  const dark = () => root.dataset.theme ? root.dataset.theme === 'dark' : matchMedia('(prefers-color-scheme: dark)').matches;
  document.querySelector('.theme')?.addEventListener('click', () => {
    root.dataset.theme = dark() ? 'light' : 'dark';
    try { localStorage.setItem('theme', root.dataset.theme); } catch (e) {}
  });

  const tip = document.querySelector('.tip');
  let shown = null;
  const place = (x, y) => {
    const r = tip.getBoundingClientRect();
    tip.style.left = Math.max(8, Math.min(innerWidth - r.width - 8, x + 14)) + 'px';
    tip.style.top = (y + r.height + 26 > innerHeight ? y - r.height - 12 : y + 18) + 'px';
  };
  document.addEventListener('pointermove', e => {
    const el = e.target.closest?.('[data-tip]');
    if (!el) { if (shown) { tip.hidden = true; shown = null; } return; }
    if (el !== shown) { tip.textContent = el.dataset.tip; tip.hidden = false; shown = el; }
    place(e.clientX, e.clientY);
  });
  document.addEventListener('pointerleave', () => { tip.hidden = true; shown = null; });
  addEventListener('scroll', () => { if (shown) { tip.hidden = true; shown = null; } }, { passive: true });

  const still = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const clips = document.querySelectorAll('video[data-autoplay]');
  if (still) clips.forEach(v => { if (!v.classList.contains('hero-bg')) v.controls = true; });
  else if ('IntersectionObserver' in window) {
    const io = new IntersectionObserver(es => es.forEach(e => {
      const v = e.target;
      if (e.isIntersecting) { v.preload = 'auto'; v.play().catch(() => { v.controls = true; }); } else v.pause();
    }), { threshold: 0.25 });
    clips.forEach(v => io.observe(v));
  }

  const links = [...document.querySelectorAll('.nav nav a')];
  const secs = links.map(a => document.querySelector(a.getAttribute('href'))).filter(Boolean);
  if ('IntersectionObserver' in window && secs.length) {
    const io = new IntersectionObserver(es => es.forEach(e => {
      if (e.isIntersecting) links.forEach(a => a.classList.toggle('on', a.getAttribute('href') === '#' + e.target.id));
    }), { rootMargin: '-45% 0px -50% 0px' });
    secs.forEach(s => io.observe(s));
  }

  document.querySelectorAll('.copy').forEach(b => b.addEventListener('click', async () => {
    const text = document.getElementById(b.dataset.copy).textContent;
    try { await navigator.clipboard.writeText(text); b.textContent = 'Copied'; } catch (e) { b.textContent = 'Select and copy'; }
    setTimeout(() => { b.textContent = 'Copy'; }, 1600);
  }));
})();
