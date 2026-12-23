//! The computing of the rover's brain: the heavy loops of the vision, where the rover is, the map and the
//! way through it. Every function gives the same numbers as the Kotlin version it stands in for;
//! `NativeVisionTest`, `NativeBrainTest` and recorded drives check that. Nothing here keeps anything
//! between two calls, and nothing here decides about safety.

mod brain;
mod jni;
mod locate;
mod map;
mod math;
mod picture;
mod plan;
mod track;
mod ways;
