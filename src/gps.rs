use defmt::{debug, error, info, trace, warn};
use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Sender},
};
use esp_hal::{
    Async,
    gpio::{Input, InputConfig, InputPin, Pull, interconnect::PeripheralOutput},
    uart::{self, Instance, RxError, Uart},
};
use heapless::string::String;
use nmea::{
    ParseResult,
    sentences::{
        FixType, GgaData, GllData, GsaData, GstData, GsvData, RmcData, TxtData, VtgData,
        gnss_type::GnssSystemId, gsa::GsaMode2, rmc::RmcStatusOfFix,
    },
};
use zerocopy::{
    Immutable, IntoBytes,
    byteorder::big_endian::{F32, F64},
};

const MIN_SPEED_THRESHOLD_KNOTS: f32 = 1.35;
const MAX_HDOP: f32 = 2.0;
const MAX_HORIZONTAL_SD_M: f32 = 3.0;
const LATCH_MISS_LIMIT: u8 = 2;

#[repr(C)]
#[derive(Clone, Copy, IntoBytes, Immutable)]
pub struct GpsData {
    pub lat: F64,
    pub lon: F64,
    pub speed_knots: F32,
    pub hdop: F32,
    pub satellites: u8,
    pub true_course: F32,
    pub magnetic_course: F32,
}

pub static GPS_CHANNEL: Channel<CriticalSectionRawMutex, GpsData, 4> = Channel::new();

#[derive(defmt::Format)]
struct Latch {
    open: bool,
    fresh: bool,
    misses: u8,
    /// Set once a sentence arrives. Cleared when it misses twice, so an
    /// optional sentence drops out of the gate instead of blocking forever.
    present: bool,
}

impl Latch {
    const fn closed() -> Self {
        Self {
            open: false,
            fresh: false,
            misses: 0,
            present: false,
        }
    }

    fn observe(&mut self, open: bool) {
        self.open = open;
        self.fresh = true;
        self.misses = 0;
        self.present = true;
    }

    /// Updates the gate without counting the sentence as a renewal.
    fn set_open(&mut self, open: bool) {
        self.open = open;
        if !open {
            self.present = false;
        }
    }

    /// A missing sentence still counts on the next RMC. A second miss closes it.
    /// Returns whether this call expired a sentence that was still in play.
    fn age(&mut self) -> bool {
        if self.fresh {
            self.misses = 0;
            self.fresh = false;
            return false;
        }
        self.misses = self.misses.saturating_add(1);
        if self.misses >= LATCH_MISS_LIMIT && (self.open || self.present) {
            self.open = false;
            self.present = false;
            return true;
        }
        false
    }
}

pub struct GPSReader {
    nmea_line: String<128>,
    satellites: u8,
    hdop: f32,
    gga: Latch,
    gsa: Latch,
    gst: Latch,
    /// Constellations currently reporting a 3D fix. Bit 7 is an unknown system.
    gsa_bits: u8,
    vtg_true_course: Option<f32>,
    vtg_speed_knots: Option<f32>,
}

impl GPSReader {
    pub fn new() -> Self {
        Self {
            nmea_line: String::new(),
            satellites: 0,
            hdop: 99.0,
            gga: Latch::closed(),
            gsa: Latch::closed(),
            gst: Latch::closed(),
            gsa_bits: 0,
            vtg_true_course: None,
            vtg_speed_knots: None,
        }
    }

    pub async fn read_and_produce<const N: usize>(
        &mut self,
        uart_gps: &mut Uart<'_, Async>,
        sender: Sender<'_, CriticalSectionRawMutex, GpsData, N>,
    ) {
        let mut rx_buf = [0u8; 128];

        match uart_gps.read_async(&mut rx_buf).await {
            Ok(bytes_read) => {
                for &byte in &rx_buf[..bytes_read] {
                    let c = byte as char;
                    if c == '\n' {
                        match nmea::parse_str(self.nmea_line.trim()) {
                            Ok(ParseResult::GGA(gga)) => self.observe_gga(&gga),
                            Ok(ParseResult::GSA(gsa)) => self.observe_gsa(&gsa),
                            Ok(ParseResult::GST(gst)) => self.observe_gst(&gst),
                            Ok(ParseResult::VTG(vtg)) => self.observe_vtg(&vtg),
                            Ok(ParseResult::GLL(gll)) => self.observe_gll(&gll),
                            Ok(ParseResult::GSV(gsv)) => self.observe_gsv(&gsv),
                            Ok(ParseResult::TXT(txt)) => self.observe_txt(&txt),
                            Ok(ParseResult::RMC(rmc)) => {
                                if let Some(payload) = self.publish_rmc(&rmc) {
                                    if sender.try_send(payload).is_err() {
                                        trace!("gps channel full, sample dropped");
                                    }
                                }
                            }
                            Ok(other) => warn!("nmea ignored: {}", other),
                            Err(e) => {
                                warn!("nmea parse: {} line={}", e, self.nmea_line)
                            }
                        }
                        self.nmea_line.clear();
                    } else if c != '\r' {
                        let _ = self.nmea_line.push(c);
                    }
                }
            }
            Err(RxError::FifoOverflowed | RxError::FrameFormatViolated) => {
                warn!("GPS UART RX glitch/overflow (discarding partial line)");
                self.nmea_line.clear();
            }
            Err(e) => {
                error!("UART read error: {}", e);
            }
        }
    }

    fn observe_gga(&mut self, gga: &GgaData) {
        if let Some(hdop) = gga.hdop {
            self.hdop = hdop;
        }
        self.satellites = gga.fix_satellites.unwrap_or(0).min(u32::from(u8::MAX)) as u8;
        let hdop_ok = gga.hdop.is_some_and(|hdop| hdop <= MAX_HDOP);
        self.gga.observe(hdop_ok && acceptable_fix(gga.fix_type));
        trace!("gga={} sats={=u8}", gga, self.satellites);
    }

    fn observe_gsa(&mut self, gsa: &GsaData) {
        let bit = constellation_bit(gsa.system_id, gsa.talker_id.as_str());
        if gsa.mode2 == GsaMode2::Fix3D {
            self.gsa_bits |= bit;
            self.gsa.observe(true);
        } else {
            self.gsa_bits &= !bit;
            self.gsa.set_open(self.gsa_bits != 0);
        }
        trace!("gsa={} bits={=u8:#04x}", gsa, self.gsa_bits);
    }

    fn observe_gst(&mut self, gst: &GstData) {
        let accurate = match (gst.lat_sd, gst.long_sd) {
            (Some(lat_sd), Some(long_sd)) => {
                lat_sd < MAX_HORIZONTAL_SD_M && long_sd < MAX_HORIZONTAL_SD_M
            }
            _ => false,
        };
        self.gst.observe(accurate);
        trace!("gst={}", gst);
    }

    fn observe_vtg(&mut self, vtg: &VtgData) {
        if let Some(true_course) = vtg.true_course {
            self.vtg_true_course = Some(true_course);
        }
        if let Some(speed_knots) = vtg.speed_over_ground {
            self.vtg_speed_knots = Some(speed_knots);
        }
        trace!("vtg={}", vtg);
    }

    fn observe_gll(&mut self, gll: &GllData) {
        trace!("gll={}", gll);
    }

    fn observe_gsv(&mut self, gsv: &GsvData) {
        trace!("gsv={}", gsv);
    }

    fn observe_txt(&mut self, txt: &TxtData) {
        trace!("txt={}", txt);
    }

    fn publish_rmc(&mut self, rmc: &RmcData) -> Option<GpsData> {
        if self.gga.age() {
            trace!("gga latch expired");
        }
        if self.gsa.age() {
            self.gsa_bits = 0;
            trace!("gsa latch expired");
        }
        if self.gst.age() {
            trace!("gst latch expired");
        }

        let status_ok = matches!(
            rmc.status_of_fix,
            RmcStatusOfFix::Autonomous | RmcStatusOfFix::Differential
        );
        let Some((lat, lon)) = rmc.lat.zip(rmc.lon) else {
            trace!(
                "rmc dropped: missing position, status={:?}",
                rmc.status_of_fix
            );
            return None;
        };
        let gst_blocks = self.gst.present && !self.gst.open;
        if !status_ok || !self.gga.open || !self.gsa.open || gst_blocks {
            trace!(
                "rmc dropped: status={:?} gga={=bool} gsa={=bool} gsa_bits={=u8:#04x} gst_present={=bool} gst_open={=bool}",
                rmc.status_of_fix,
                self.gga.open,
                self.gsa.open,
                self.gsa_bits,
                self.gst.present,
                self.gst.open
            );
            return None;
        }

        let true_course = rmc.true_course.or(self.vtg_true_course);
        let raw_speed_knots = rmc
            .speed_over_ground
            .or(self.vtg_speed_knots)
            .unwrap_or(0.0);
        let speed_knots =
            if !raw_speed_knots.is_finite() || raw_speed_knots < MIN_SPEED_THRESHOLD_KNOTS {
                0.0
            } else {
                raw_speed_knots
            };

        let true_course_deg = course_or_nan(true_course);
        let magnetic_course_deg = magnetic_course(true_course, rmc.magnetic_variation);
        debug!(
            "rmc publish {=f64},{=f64} sog={=f32}->{=f32} course={=f32}/{=f32}",
            lat, lon, raw_speed_knots, speed_knots, true_course_deg, magnetic_course_deg,
        );

        Some(GpsData {
            lat: lat.into(),
            lon: lon.into(),
            speed_knots: speed_knots.into(),
            hdop: self.hdop.into(),
            satellites: self.satellites,
            true_course: true_course_deg.into(),
            magnetic_course: magnetic_course_deg.into(),
        })
    }
}

fn acceptable_fix(fix_type: Option<FixType>) -> bool {
    matches!(
        fix_type,
        Some(FixType::Gps | FixType::DGps | FixType::Pps | FixType::Rtk | FixType::FloatRtk)
    )
}

fn constellation_bit(system_id: Option<GnssSystemId>, talker_id: &str) -> u8 {
    let system_id = system_id.or(match talker_id {
        "GP" => Some(GnssSystemId::Gps),
        "GL" => Some(GnssSystemId::Glonass),
        "GA" => Some(GnssSystemId::Galileo),
        "GB" | "BD" => Some(GnssSystemId::Beidou),
        _ => None,
    });
    match system_id {
        Some(GnssSystemId::Gps) => 1 << 0,
        Some(GnssSystemId::Glonass) => 1 << 1,
        Some(GnssSystemId::Galileo) => 1 << 2,
        Some(GnssSystemId::Beidou) => 1 << 3,
        None => 1 << 7,
    }
}

fn course_or_nan(true_course: Option<f32>) -> f32 {
    true_course.map_or(f32::NAN, normalize_course)
}

fn magnetic_course(true_course: Option<f32>, variation: Option<f32>) -> f32 {
    match (true_course, variation) {
        (Some(true_course), Some(variation)) => normalize_course(true_course - variation),
        _ => f32::NAN,
    }
}

fn normalize_course(degrees: f32) -> f32 {
    let wrapped = degrees % 360.0;
    if wrapped < 0.0 {
        wrapped + 360.0
    } else {
        wrapped
    }
}

pub async fn start_gps(
    uart_hal: impl Instance + 'static,
    rx_pin: impl InputPin + 'static,
    tx_pin: impl PeripheralOutput<'static>,
    baudrate: u32,
    spawner: &Spawner,
) {
    // Prevents the RX pin (GPIO16) from floating and generating a flood of interrupts
    // before the GPS module becomes active
    let rx_pullup = Input::new(rx_pin, InputConfig::default().with_pull(Pull::Up));

    let uart_gps = Uart::new(uart_hal, uart::Config::default().with_baudrate(baudrate))
        .expect("failed to create uart_gps")
        .with_rx(rx_pullup.peripheral_input())
        .with_tx(tx_pin)
        .into_async();

    spawner.spawn(gps_producer_task(rx_pullup, uart_gps).expect("failed to spawn GPS task"));
}

#[embassy_executor::task]
pub async fn gps_producer_task(_rx_pullup: Input<'static>, mut uart_gps: Uart<'static, Async>) {
    let mut reader = GPSReader::new();
    let sender = GPS_CHANNEL.sender();

    info!("waiting for GPS signal from satellites...");
    loop {
        reader.read_and_produce(&mut uart_gps, sender).await;
    }
}
