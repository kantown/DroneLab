declare const __DRONELAB_SIM_ID__: number | undefined;

// The name the sim id plugin defines (plugins/simId.ts). A define replaces a name only where the code
// spells it out, so SIM_ID spells it too.
export const SIM_ID_DEFINE = '__DRONELAB_SIM_ID__';

// A test runs without the plugin and gets 0, an unknown sim.
export const SIM_ID: number = typeof __DRONELAB_SIM_ID__ === 'number' ? __DRONELAB_SIM_ID__ : 0;
