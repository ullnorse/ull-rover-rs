//! The network the server runs on: the rover's own, or with the `home-wifi`
//! feature the one at home.

use embassy_executor::Spawner;
use embassy_net::Stack;
use ull_esp_board_esp32_cam::Wifi;
use ull_esp_platform::config::WifiConfig;
use ull_esp_platform::flash::Flash;
use ull_esp_platform::wifi::WifiStackResources;

use crate::StartError;

/// The server's, plus one for DHCP: the server on the rover's own network,
/// the client at home.
static RESOURCES: WifiStackResources<{ crate::server::SOCKETS + 1 }> = WifiStackResources::new();

/// Maximum Wi-Fi transmit power in 0.25 dBm steps (`8..=80`, i.e. 2..=20 dBm).
/// Defaults to `68` (17.00 dBm) to keep PA supply spikes and close-range EVM
/// distortion down while retaining indoor range.
const TX_POWER_QDBM: i8 = match option_env!("ROVER_WIFI_TX_POWER_QDBM") {
    Some(power) => match i8::from_str_radix(power, 10) {
        Ok(power @ 8..=80) => power,
        _ => panic!("ROVER_WIFI_TX_POWER_QDBM must be 8 to 80"),
    },
    None => 68,
};

#[cfg(not(feature = "home-wifi"))]
pub use own::{signal, start};

#[cfg(not(feature = "home-wifi"))]
mod own {
    use embassy_net::Ipv4Address;
    use ull_esp_platform::wifi::{AccessPointNetwork, Gateway, access_point_rssi_dbm};

    use super::*;

    const NAME: &str = match option_env!("ROVER_AP_SSID") {
        Some(name) => name,
        None => "ull-rover",
    };
    /// Public, as it stands in this file: it keeps out nobody who looks.
    const DEFAULT_PASSWORD: &str = "rover-camera";
    const PASSWORD: &str = match option_env!("ROVER_AP_PASSWORD") {
        Some(password) => password,
        None => DEFAULT_PASSWORD,
    };
    /// 1 to 11. Which one is free depends on the place.
    const CHANNEL: u8 = match option_env!("ROVER_AP_CHANNEL") {
        Some(channel) => match u8::from_str_radix(channel, 10) {
            Ok(channel @ 1..=11) => channel,
            _ => panic!("ROVER_AP_CHANNEL must be 1 to 11"),
        },
        None => 1,
    };
    const _: () = {
        assert!(
            !NAME.is_empty() && NAME.len() <= 32,
            "ROVER_AP_SSID must have 1 to 32 bytes"
        );
        assert!(
            PASSWORD.len() >= 8 && PASSWORD.len() <= 63,
            "ROVER_AP_PASSWORD must have 8 to 63 characters"
        );
    };

    /// No gateway: the phone should keep using mobile data for everything
    /// but the rover, and without a DNS server that answers every name it has
    /// no captive portal to show.
    const NETWORK: AccessPointNetwork = AccessPointNetwork {
        ip: Ipv4Address::new(192, 168, 4, 1),
        gateway: Gateway::None,
        channel: CHANNEL,
        max_tx_power_qdbm: Some(TX_POWER_QDBM),
    };

    pub fn start(spawner: Spawner, wifi: Wifi, _: Flash) -> Result<Stack<'static>, StartError> {
        let config = WifiConfig::new(NAME, PASSWORD);
        let stack = wifi.into_access_point(spawner, &config, NETWORK, &RESOURCES)?;
        let password = match option_env!("ROVER_AP_PASSWORD") {
            Some(_) => "set by ROVER_AP_PASSWORD",
            None => DEFAULT_PASSWORD,
        };
        log::info!(
            "join the Wi-Fi network \"{NAME}\", password: {password}, channel {CHANNEL} \
             (HT20, DTIM 1, TX power {}.{:02} dBm / {TX_POWER_QDBM} qdBm)",
            TX_POWER_QDBM / 4,
            (TX_POWER_QDBM % 4) * 25,
        );
        Ok(stack)
    }

    /// Signal strength in dBm of the weakest phone joined to the rover's AP.
    pub fn signal() -> Option<i8> {
        access_point_rssi_dbm()
    }
}

#[cfg(feature = "home-wifi")]
pub use home::{signal, start};

#[cfg(feature = "home-wifi")]
mod home {
    use ull_esp_board_esp32_cam::BoardError;
    use ull_esp_platform::settings::{self, Source};
    use ull_esp_platform::wifi::{StationNetworkConfig, rssi_dbm};

    use super::*;

    /// Name and password are the ones saved on the board, or else those of
    /// the build (`~/.config/ull-esp/device.env`).
    pub fn start(spawner: Spawner, wifi: Wifi, flash: Flash) -> Result<Stack<'static>, StartError> {
        let mut flash = flash.into_storage().map_err(BoardError::from)?;
        let (settings, source) = settings::load(&mut flash, ull_esp_platform::built_in_settings!());
        let origin = match source {
            Source::Saved => "saved on the board",
            Source::BuiltIn => "from the build",
            Source::None => return Err(StartError::NoCredentials),
        };
        let name = settings.wifi_ssid.as_str();
        log::info!(
            "joining the Wi-Fi network \"{name}\" ({origin}, HT20, TX power {}.{:02} dBm / \
             {TX_POWER_QDBM} qdBm)",
            TX_POWER_QDBM / 4,
            (TX_POWER_QDBM % 4) * 25,
        );
        let config = WifiConfig::new(name, settings.wifi_password.as_str());
        let net_config = StationNetworkConfig::dhcpv4().with_max_tx_power_qdbm(TX_POWER_QDBM);
        let station = wifi.into_station_with(spawner, &config, net_config, &RESOURCES)?;
        Ok(station.stack())
    }

    /// The home network's signal at the rover.
    pub fn signal() -> Option<i8> {
        rssi_dbm().and_then(|dbm| i8::try_from(dbm).ok())
    }
}
