include!("../../ull-esp-rs/examples/build_support.rs");

fn main() {
    rerun_if_changed(&[]);
    export_firmware_identity();
    // Only then, so that no other image contains a home network's password.
    if std::env::var_os("CARGO_FEATURE_HOME_WIFI").is_some() {
        export_device_env();
    }
    linker_be_nice();
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}
