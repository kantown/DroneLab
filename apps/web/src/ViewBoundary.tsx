import { Component, type ReactNode } from 'react';

interface ViewBoundaryProps {
  name: string;
  // A change in it, as a log's next sample or a seek, tries the view again: one bad frame does not keep
  // it down for the rest of the run.
  retry?: unknown;
  children: ReactNode;
}

// The 3D view and the map each load as a chunk of their own, which can fail (offline, or a deploy since
// the page loaded), and draw what a log holds, which can be damaged: either without taking the run and
// its charts down with it.
export class ViewBoundary extends Component<ViewBoundaryProps, { error: string | null }> {
  state: { error: string | null } = { error: null };

  static getDerivedStateFromError(error: unknown) {
    return { error: error instanceof Error ? error.message : String(error) };
  }

  componentDidUpdate(previous: ViewBoundaryProps) {
    if (this.state.error !== null && previous.retry !== this.props.retry) this.setState({ error: null });
  }

  render() {
    if (this.state.error === null) return this.props.children;
    return (
      <p className="subtitle">
        The {this.props.name} could not load: {this.state.error}.
      </p>
    );
  }
}
