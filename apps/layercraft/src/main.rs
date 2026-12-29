//! layercraft: compile a solid down to a print on a Bambu Lab X2D, with every stage open.
//!
//!   layercraft compile part.3mf --out part.gcode.3mf [--quality 0.12] [--material petg-tr]
//!                                           [--emit paths=p.json] [--from paths=p.json]
//!                                           [--emit program=p.ply]  a stage as a picture
//!                                           [--flat]  every layer flat, none bent
//!                                           [--brim 5]  loops round the foot, to hold it down
//!                                           [--colour #RRGGBB,…]  one per material (the 3MF's)
//!                                           [--material petg-tr,pla]  one per material
//!                                           [--support 2]  the supports in that filament
//!                                           [--support-interface 3]  the supports' top in one
//!   layercraft view part.3mf --out view.json   a SolidCraft script drawing the toolpaths
//!   layercraft merge a.json b.gcode.3mf --out plate.gcode.3mf   several programs on one plate
//!   layercraft compare ours.gcode.3mf theirs.gcode   side by side, layer by layer
//!   layercraft simulate part.gcode.3mf [--material petg-tr]   the heat of each layer, foreseen
//!
//! Nothing here sends a file to a printer or starts a print.

mod commands;
mod compare;
mod defaults;
mod deliver;
mod pipeline;
mod settings;
mod simulate;

use clap::Parser;

fn main() -> std::process::ExitCode {
    let cli = commands::Cli::parse();
    // A bug must not take the user's files down with it: report it as an error.
    match std::panic::catch_unwind(|| commands::run(cli)) {
        Ok(Ok(())) => std::process::ExitCode::SUCCESS,
        Ok(Err(e)) => {
            eprintln!("error: {e}");
            std::process::ExitCode::FAILURE
        }
        Err(_) => {
            eprintln!("error: internal error (a bug in layercraft); nothing was written to the printer");
            std::process::ExitCode::FAILURE
        }
    }
}
