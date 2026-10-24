// Typecheck fails here if DOM types leak into the headless packages (CLAUDE.md MUST 4).
// @ts-expect-error window is a DOM global
export const domGuard: unknown = window;
