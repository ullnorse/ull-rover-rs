include!("../../ull-esp-rs/examples/build_support.rs");

fn main() {
    rerun_if_changed(&[]);
    export_firmware_identity();
    // Only then, so that no other image contains a home network's password.
    if std::env::var_os("CARGO_FEATURE_HOME_WIFI").is_some() {
        export_device_env();
    }
    // `ull-esp-platform` (`coex`) references `esp_coex_preference_set`, while
    // `esp-wifi-sys-esp32`'s `libcoexist.a` exports `coex_preference_set` with
    // identical ABI (`enum -> esp_err_t`).
    if std::env::var_os("CARGO_FEATURE_XBOX_BLE").is_some() {
        let prefix = if std::env::var("TARGET").is_ok_and(|target| target.starts_with("xtensa")) {
            "-Wl,"
        } else {
            ""
        };
        println!("cargo:rustc-link-arg={prefix}--defsym=esp_coex_preference_set=coex_preference_set");
    }
    linker_be_nice();
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}
