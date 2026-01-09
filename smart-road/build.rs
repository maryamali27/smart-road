use std::env;
use std::path::Path;
use std::fs;

fn main() {
    let out_dir = env::var("OUT_DIR").unwrap();
    let target_dir = Path::new(&out_dir).parent().unwrap().parent().unwrap().parent().unwrap();

    // Copy DLLs to target directory
    fs::copy("sdl2/SDL2-2.30.10/lib/x64/SDL2.dll", target_dir.join("SDL2.dll")).unwrap_or_default();
    fs::copy("sdl2_image/SDL2_image-2.8.4/lib/x64/SDL2_image.dll", target_dir.join("SDL2_image.dll")).unwrap_or_default();
    fs::copy("sdl2_ttf/SDL2_ttf-2.22.0/lib/x64/SDL2_ttf.dll", target_dir.join("SDL2_ttf.dll")).unwrap_or_default();

    // Link search paths
    println!("cargo:rustc-link-search=native=sdl2/SDL2-2.30.10/lib/x64");
    println!("cargo:rustc-link-search=native=sdl2_image/SDL2_image-2.8.4/lib/x64");
    println!("cargo:rustc-link-search=native=sdl2_ttf/SDL2_ttf-2.22.0/lib/x64");

    // Rerun if libraries change
    println!("cargo:rerun-if-changed=sdl2/SDL2-2.30.10/lib/x64/SDL2.lib");
    println!("cargo:rerun-if-changed=sdl2_image/SDL2_image-2.8.4/lib/x64/SDL2_image.lib");
    println!("cargo:rerun-if-changed=sdl2_ttf/SDL2_ttf-2.22.0/lib/x64/SDL2_ttf.lib");
}