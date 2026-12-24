//! The computing of the rover's brain: the heavy loops of the vision, where the rover is, the map and the
//! way through it. Every function gives the same numbers as the Kotlin version it stands in for;
//! `NativeVisionTest`, `NativeBrainTest` and recorded drives check that. Only `places` (known floor and closing the way
//! round) has no Kotlin version: without the library the rover does without it. Only `memory` keeps something between
//! two calls. The safety gate and the arbiter (`gate`) are always worked out in Kotlin as well, and the stricter answer is
//! the one that is sent.

mod brain;
mod decide;
mod floor_match;
mod gate;
mod jni;
mod locate;
mod map;
mod math;
mod memory;
mod picture;
mod places;
mod plan;
mod pose_graph;
mod split;
mod track;
mod turns;
mod ways;
