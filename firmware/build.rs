fn main() {
    for path in ["build.rs", "Cargo.toml", "src"] {
        println!("cargo:rerun-if-changed={path}");
    }
    export_firmware_identity();
    // Only then, so that no other image contains a home network's password.
    if std::env::var_os("CARGO_FEATURE_HOME_WIFI").is_some() {
        export_device_env();
    }
    linker_be_nice();
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}

fn export_firmware_identity() {
    let epoch = std::env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|value| value.parse().ok())
        .or_else(git_commit_epoch)
        .unwrap_or(0);
    let rev = git_output(&["rev-parse", "--short=7", "HEAD"]).unwrap_or_else(|| "nogit".to_string());
    let mut version = format!(
        "{}+{rev}-{epoch}",
        std::env::var("CARGO_PKG_VERSION").unwrap()
    );
    version.truncate(31);

    let (date, time) = utc_date_time(epoch);
    println!("cargo:rustc-env=FIRMWARE_VERSION={version}");
    println!(
        "cargo:rustc-env=FIRMWARE_SECURE_VERSION={}",
        epoch.min(u64::from(u32::MAX))
    );
    println!("cargo:rustc-env=FIRMWARE_BUILD_DATE={date}");
    println!("cargo:rustc-env=FIRMWARE_BUILD_TIME={time}");
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
}

fn git_commit_epoch() -> Option<u64> {
    git_output(&["log", "-1", "--format=%ct", "HEAD"])?.parse().ok()
}

fn git_output(args: &[&str]) -> Option<String> {
    let output = std::process::Command::new("git").args(args).output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8(output.stdout).ok()?;
    let trimmed = text.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_string())
}

fn export_device_env() {
    const KEYS: [&str; 4] = [
        "WIFI_SSID",
        "WIFI_PASSWORD",
        "FLEET_BASE_URL",
        "OTA_PUBLIC_KEY",
    ];

    println!("cargo:rerun-if-env-changed=ULL_ESP_CONFIG");
    for key in KEYS {
        println!("cargo:rerun-if-env-changed={key}");
    }

    let path = match std::env::var_os("ULL_ESP_CONFIG") {
        Some(path) => std::path::PathBuf::from(path),
        None => match std::env::var_os("HOME") {
            Some(home) => std::path::PathBuf::from(home).join(".config/ull-esp/device.env"),
            None => return,
        },
    };
    if path.exists() {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let Ok(contents) = std::fs::read_to_string(&path) else {
        println!(
            "cargo:warning={} not found: no built-in Wi-Fi, fleet server or update key",
            path.display()
        );
        return;
    };

    for line in contents.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Some((key, value)) = line.split_once('=') else {
            continue;
        };
        let key = key.trim();
        if !KEYS.contains(&key) || std::env::var_os(key).is_some() {
            continue;
        }
        let mut value = value.trim();
        if value.len() >= 2
            && ((value.starts_with('"') && value.ends_with('"'))
                || (value.starts_with('\'') && value.ends_with('\'')))
        {
            value = &value[1..value.len() - 1];
        }
        println!("cargo:rustc-env={key}={value}");
    }
}

fn utc_date_time(epoch: u64) -> (String, String) {
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let days = (epoch / 86_400) as i64;
    let seconds = epoch % 86_400;
    // Civil-from-days (Howard Hinnant).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    (
        format!("{} {day:02} {year}", MONTHS[(month - 1) as usize]),
        format!(
            "{:02}:{:02}:{:02}",
            seconds / 3600,
            seconds / 60 % 60,
            seconds % 60
        ),
    )
}

fn linker_be_nice() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() > 1 {
        let kind = &args[1];
        let what = &args[2];

        match kind.as_str() {
            "undefined-symbol" => match what.as_str() {
                what if what.starts_with("_defmt_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `defmt` not found - make sure `defmt.x` is added as a linker script and you have included `use defmt_rtt as _;`"
                    );
                    eprintln!();
                }
                "_stack_start" => {
                    eprintln!();
                    eprintln!("💡 Is the linker script `linkall.x` missing?");
                    eprintln!();
                }
                what if what.starts_with("esp_rtos_") => {
                    eprintln!();
                    eprintln!(
                        "💡 `esp-radio` has no scheduler enabled. Make sure you have initialized `esp-rtos` or provided an external scheduler."
                    );
                    eprintln!();
                }
                "embedded_test_linker_file_not_added_to_rustflags" => {
                    eprintln!();
                    eprintln!(
                        "💡 `embedded-test` not found - make sure `embedded-test.x` is added as a linker script for tests"
                    );
                    eprintln!();
                }
                "free"
                | "malloc"
                | "calloc"
                | "get_free_internal_heap_size"
                | "malloc_internal"
                | "realloc_internal"
                | "calloc_internal"
                | "free_internal" => {
                    eprintln!();
                    eprintln!(
                        "💡 Did you forget the `esp-alloc` dependency or didn't enable the `compat` feature on it?"
                    );
                    eprintln!();
                }
                _ => (),
            },
            _ => {
                std::process::exit(1);
            }
        }

        std::process::exit(0);
    }

    // Xtensa links through GCC, which takes linker flags behind `-Wl,`;
    // RISC-V chips link with rust-lld directly.
    let prefix = if std::env::var("TARGET").is_ok_and(|target| target.starts_with("xtensa")) {
        "-Wl,"
    } else {
        ""
    };
    println!(
        "cargo:rustc-link-arg={prefix}--error-handling-script={}",
        std::env::current_exe().unwrap().display()
    );
}
