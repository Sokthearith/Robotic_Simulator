// Tiny observable store for the start screen.
// The authoritative robot session and device connection live in the Python
// backend; this mirrors them so every view renders from one state object.

export function createStore(initial) {
    let state = { ...initial };
    const subscribers = new Set();

    return {
        get: () => state,
        set(patch) {
            state = { ...state, ...(typeof patch === 'function' ? patch(state) : patch) };
            for (const fn of subscribers) fn(state);
        },
        subscribe(fn) {
            subscribers.add(fn);
            fn(state);
            return () => subscribers.delete(fn);
        },
    };
}

export const initialState = {
    socket: 'connecting',     // connecting | open | closed
    info: null,               // server.info: app, version, capabilities, robots
    session: { robot_type: null },
    ports: [],
    portsLoaded: false,
    portsLoading: false,
    device: { state: 'disconnected' },
    log: [],
    lastError: null,
    robot: { connected: false, detected: false, hello: {}, config: null, status: {}, faults: [] },
};

export const LOG_LIMIT = 300;
