/** ⓘ tooltips show on hover and focus (CSS); Esc hides the one in focus (WCAG 1.4.13). */
export function wireTooltips(): void {
  document.addEventListener('keydown', (event) => {
    if (event.key !== 'Escape') return;
    const target = event.target;
    if (target instanceof HTMLElement && target.classList.contains('term-tip')) {
      target.dataset['tipHidden'] = 'true';
      target.addEventListener('blur', () => delete target.dataset['tipHidden'], { once: true });
    }
  });
}
