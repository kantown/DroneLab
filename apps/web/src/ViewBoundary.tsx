import { Component, type ReactNode } from 'react';

// The 3D view loads as a chunk of its own, which can fail (offline, or a deploy since the page loaded)
// without taking the run and its charts down with it.
export class ViewBoundary extends Component<{ children: ReactNode }, { error: string | null }> {
  state: { error: string | null } = { error: null };

  static getDerivedStateFromError(error: unknown) {
    return { error: error instanceof Error ? error.message : String(error) };
  }

  render() {
    if (this.state.error === null) return this.props.children;
    return <p className="subtitle">The 3D view could not load: {this.state.error}.</p>;
  }
}
