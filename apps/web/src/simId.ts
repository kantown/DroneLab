declare const __DRONELAB_SIM_ID__: number | undefined;

// The sim id plugin defines it (plugins/simId.ts); a test runs without the plugin and gets 0, an
// unknown sim.
export const SIM_ID: number = typeof __DRONELAB_SIM_ID__ === 'number' ? __DRONELAB_SIM_ID__ : 0;
