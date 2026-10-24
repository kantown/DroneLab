// Lowercase ASCII letters, digits and dashes only, so the name is safe on every file system.
export function recordingFileName(scenarioName: string): string {
  const slug = scenarioName
    .normalize('NFKD')
    .replace(/[̀-ͯ]/g, '')
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .slice(0, 64)
    .replace(/^-+|-+$/g, '');
  return `${slug || 'run'}.json`;
}

export function downloadJson(json: string, fileName: string) {
  const url = URL.createObjectURL(new Blob([json], { type: 'application/json' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = fileName;
  document.body.append(link);
  link.click();
  link.remove();
  // Not revoked at once: some browsers only read the URL after click() has returned.
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}
