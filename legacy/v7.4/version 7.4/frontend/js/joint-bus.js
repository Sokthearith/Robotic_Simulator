// Small event bus shared by Hardware control and the Robot model panel.
//   select    a joint was selected (in the hardware table, the 3D view or the diagram)
//   added     a joint was just added (plays the "appear" animation)
//   model     the robot model changed (joint names/count)
//   hardware  the hardware draft changed (drivers, CAN IDs per joint)
//   apply-joints  the model asks Hardware control to take over its joint names
//   calibrated    the calibration wizard saved a joint (Hardware control re-reads the board config)

const bus = new EventTarget();
let currentModel = null;
let currentHardware = null;
let currentSelection = null;

function on(type, fn) {
    const handler = ev => fn(ev.detail);
    bus.addEventListener(type, handler);
    return () => bus.removeEventListener(type, handler);
}

function emit(type, detail) {
    bus.dispatchEvent(new CustomEvent(type, { detail }));
}

export function selectJoint(index, source) {
    currentSelection = index;
    emit('select', { index, source });
}
export const onSelect = fn => on('select', fn);
export const getSelection = () => currentSelection;

export const announceAdded = (index, source) => emit('added', { index, source });
export const onAdded = fn => on('added', fn);

export function publishModel(model) {
    currentModel = model;
    emit('model', model);
}
export const onModel = fn => on('model', fn);
export const getModel = () => currentModel;

export function publishHardware(draft) {
    currentHardware = draft;
    emit('hardware', draft);
}
export const onHardware = fn => on('hardware', fn);
export const getHardware = () => currentHardware;

export const requestApplyJoints = (names, models = null) => emit('apply-joints', { names, models });
export const onApplyJoints = fn => on('apply-joints', fn);

// A model joint was deleted: hardware joints linked to later model joints shift down by one
export const announceModelJointRemoved = index => emit('model-joint-removed', { index });
export const onModelJointRemoved = fn => on('model-joint-removed', fn);

// The calibration wizard applied / saved a joint's calibration on the board (v7.1)
export const announceCalibrated = detail => emit('calibrated', detail);
export const onCalibrated = fn => on('calibrated', fn);

// The Robot model panel's displayed pose (manual / follow encoders / demo), ~30 Hz (v7.2)
let currentPose = null;
export function publishPose(q) {
    currentPose = q;
    emit('pose', q);
}
export const onPose = fn => on('pose', fn);
export const getPose = () => currentPose;

// The Robot Builder hands a finished robot to the Robot model panel (v7.3)
export const requestModel = (model, source = 'builder') => emit('request-model', { model, source });
export const onRequestModel = fn => on('request-model', fn);
