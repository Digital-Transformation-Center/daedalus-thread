/**
 * Theme observation helpers for synchronizing Three.js landing scenes
 * with Starlight's light/dark data-theme attribute.
 */

/**
 * Returns true when the document is currently using the dark theme.
 */
export function isDarkTheme(): boolean {
  return document.documentElement.dataset.theme !== 'light';
}

/**
 * Observes changes to the root data-theme attribute and invokes onChange.
 *
 * @param onChange Callback invoked with true for dark mode, false for light mode.
 * @returns Cleanup function that disconnects the MutationObserver.
 */
export function observeThemeChange(onChange: (isDark: boolean) => void): () => void {
  const observer = new MutationObserver(() => {
    onChange(isDarkTheme());
  });
  observer.observe(document.documentElement, {
    attributes: true,
    attributeFilter: ['data-theme'],
  });
  return () => observer.disconnect();
}
