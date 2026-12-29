//! The sidesticks and the speedbrake lever, drawn where FlyByWire's systems
//! put them (A32NX_Interior_Sidestick.xml, A32NX_Interior_Handling.xml
//! FBW_HANDLING_Lever_Spoilers_Template).

use systems::simulation::{SimulatorReaderWriter, VariableIdentifier, VariableRegistry};

use crate::throttle::Cockpit;
use crate::xp::{DataRef, Xplm};
use crate::Vars;

const STICK_X: &str = "fbw/cockpit/yoke_lever_stick1_l_r";
const STICK_Y: &str = "fbw/cockpit/yoke_lever_stick_fore1_aft";
const SPEEDBRAKE: &str = "fbw/cockpit/lever_speed_brake";
/// The F/O's sidestick: X-Plane has one joystick, the captain's, and the real sticks are not coupled.
const FO_STICK: [&str; 2] = ["fbw/cockpit/yoke_lever_stick2_l_r", "fbw/cockpit/yoke_lever_stick_fore2_aft"];

pub fn sidestick_fraction(position: f64) -> f64 {
    ((position + 1.) / 2.).clamp(0., 1.)
}

/// Where the A380's lever model has the lever retracted: from key 9 of 19 to
/// the last one it turns in even steps, below that it only sinks out of the
/// armed position. FlyByWire's A32NX template has it at a third, which left
/// the lever standing still for the first fifth of its travel.
const RETRACTED: f64 = 9. / 19.;

pub fn speedbrake_fraction(armed: bool, handle: f64) -> f64 {
    if armed {
        0.
    } else {
        (RETRACTED + (1. - RETRACTED) * handle).clamp(0., 1.)
    }
}

pub fn xplane_speedbrake_for_lever(fraction: f64) -> f64 {
    if fraction < RETRACTED / 2. {
        -0.5
    } else {
        ((fraction - RETRACTED) / (1. - RETRACTED)).clamp(0., 1.)
    }
}

/// How many ticks a dragged lever rests before the drag counts as over: long
/// enough for X-Plane's handle to come back through the systems, and half a
/// second at 30 fps, as there is one tick per frame.
const DRAG_REST_TICKS: u32 = 15;

/// What to do with the speedbrake lever this tick.
#[derive(Debug, PartialEq)]
enum Step {
    /// The mouse moved it: X-Plane's handle goes along.
    Send(f32),
    /// The mouse may still hold it: leave lever and handle alone.
    Hold,
    /// Nobody is dragging it: draw it where X-Plane's handle is.
    Follow,
}

/// A mouse drag of the speedbrake lever. The lever stays away from where it
/// was last drawn after the mouse has let go, so a drag has to end by itself:
/// it used to send its last position every tick for good, and a hardware
/// speedbrake axis never got through again.
#[derive(Default)]
struct Drag {
    at: Option<f32>,
    rest: u32,
}

impl Drag {
    fn step(&mut self, moved: Option<f32>) -> Step {
        if let Some(lever) = moved {
            if self.at != Some(lever) {
                *self = Self { at: Some(lever), rest: 0 };
                return Step::Send(lever);
            }
            self.rest += 1;
            if self.rest < DRAG_REST_TICKS {
                return Step::Hold;
            }
        }
        self.at = None;
        Step::Follow
    }
}

pub struct CockpitLevers {
    stick_x: VariableIdentifier,
    stick_y: VariableIdentifier,
    handle: VariableIdentifier,
    armed: VariableIdentifier,
    sticks: [Cockpit; 2],
    speedbrake: Cockpit,
    drag: Drag,
    xplane_speedbrake: Option<DataRef>,
    fo_stick: [Option<DataRef>; 2],
    ticks: u32,
}

impl CockpitLevers {
    pub fn new(vars: &mut Vars, xplm: &Xplm) -> Self {
        Self {
            stick_x: vars.get("SIDESTICK_POSITION_X".into()),
            stick_y: vars.get("SIDESTICK_POSITION_Y".into()),
            handle: vars.get("SPOILERS_HANDLE_POSITION".into()),
            armed: vars.get("SPOILERS_ARMED".into()),
            sticks: [Cockpit::new(STICK_X), Cockpit::new(STICK_Y)],
            speedbrake: Cockpit::new(SPEEDBRAKE),
            drag: Drag::default(),
            xplane_speedbrake: xplm.find("sim/cockpit2/controls/speedbrake_ratio"),
            fo_stick: [None; 2],
            ticks: 0,
        }
    }

    pub fn update(&mut self, vars: &mut Vars, xplm: &Xplm) {
        self.ticks = self.ticks.wrapping_add(1);
        let look = self.ticks % 60 == 1;
        let stick = [vars.read(&self.stick_x), vars.read(&self.stick_y)];
        for (lever, position) in self.sticks.iter_mut().zip(stick) {
            if look || lever.dataref.is_some() {
                lever.write(xplm, sidestick_fraction(position) as f32);
            }
        }
        for (d, name) in self.fo_stick.iter_mut().zip(FO_STICK) {
            if d.is_none() && look {
                *d = xplm.find(name);
            }
            if let Some(d) = *d {
                if xplm.get_f(d) != 0.5 {
                    xplm.set_f(d, 0.5);
                }
            }
        }
        if !(look || self.speedbrake.dataref.is_some()) {
            return;
        }
        match self.drag.step(self.speedbrake.moved(xplm)) {
            Step::Send(lever) => {
                if let Some(d) = self.xplane_speedbrake {
                    xplm.set_f(d, xplane_speedbrake_for_lever(lever as f64) as f32);
                }
            }
            Step::Hold => {}
            Step::Follow => {
                let armed = vars.read(&self.armed) != 0.;
                self.speedbrake.write(xplm, speedbrake_fraction(armed, vars.read(&self.handle)) as f32);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sidestick_sits_mid_clip_when_centred() {
        assert_eq!(sidestick_fraction(0.), 0.5);
        assert_eq!(sidestick_fraction(-1.), 0.);
        assert_eq!(sidestick_fraction(1.), 1.);
        assert_eq!(sidestick_fraction(3.), 1.);
    }

    #[test]
    fn the_speedbrake_lever_has_armed_retracted_and_full_positions() {
        assert_eq!(speedbrake_fraction(true, 0.7), 0.);
        assert_eq!(speedbrake_fraction(false, 0.), 9. / 19.);
        assert!((speedbrake_fraction(false, 0.5) - 14. / 19.).abs() < 1e-12, "half way between the two");
        assert_eq!(speedbrake_fraction(false, 1.), 1.);
    }

    /// A lever dragged once kept sending that position, and the hardware
    /// speedbrake axis had no effect after that.
    #[test]
    fn a_drag_of_the_speedbrake_lever_sends_each_position_once_and_ends() {
        let mut drag = Drag::default();
        assert_eq!(drag.step(None), Step::Follow);
        assert_eq!(drag.step(Some(0.35)), Step::Send(0.35));
        assert_eq!(drag.step(Some(0.367)), Step::Send(0.367));
        for _ in 1..DRAG_REST_TICKS {
            assert_eq!(drag.step(Some(0.367)), Step::Hold);
        }
        assert_eq!(drag.step(Some(0.367)), Step::Follow, "the drag is over");
        assert_eq!(drag.step(None), Step::Follow);
        assert_eq!(drag.step(Some(0.367)), Step::Send(0.367), "a new drag to the same place counts");
    }

    #[test]
    fn dragging_the_speedbrake_lever_reaches_x_planes_handle_and_back() {
        assert_eq!(xplane_speedbrake_for_lever(0.), -0.5);
        for handle in [0., 0.25, 0.5, 1.] {
            let back = xplane_speedbrake_for_lever(speedbrake_fraction(false, handle));
            assert!((back - handle).abs() < 1e-12, "{handle} -> {back}");
        }
    }
}
