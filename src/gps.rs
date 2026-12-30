use defmt::{debug, error, info, trace, warn};
use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Sender},
};
use embassy_time::{Duration, Timer};
use esp_hal::{
    Async,
    gpio::{Input, InputConfig, InputPin, Pull, interconnect::PeripheralOutput},
    uart::{self, Instance, RxError, Uart},
};
use heapless::string::String;
use nmea::{
    ParseResult,
    sentences::{FixType, GgaData, RmcData, rmc::RmcStatusOfFix},
};
use zerocopy::{
    Immutable, IntoBytes,
    byteorder::big_endian::{F32, F64},
};

const MIN_SPEED_THRESHOLD_KNOTS: f32 = 1.35;
const MAX_HDOP: f32 = 2.0;
const MAX_SATELLITES: u32 = 4;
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
}

impl GPSReader {
    pub fn new() -> Self {
        Self {
            nmea_line: String::new(),
            satellites: 0,
            hdop: 99.0,
            gga: Latch::closed(),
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
                            Ok(ParseResult::RMC(rmc)) => {
                                if let Some(payload) = self.publish_rmc(&rmc) {
                                    if sender.try_send(payload).is_err() {
                                        trace!("gps channel full, sample dropped");
                                    }
                                }
                            }
                            Ok(other) => trace!("nmea ignored: {}", other),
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
        if let Some(satellites) = gga.fix_satellites {
            self.satellites = satellites as u8;
        }
        let hdop_ok = gga.hdop.is_some_and(|hdop| hdop <= MAX_HDOP);
        let satellites_ok = gga
            .fix_satellites
            .is_some_and(|satellites| satellites >= MAX_SATELLITES);
        let type_ok = acceptable_fix(gga.fix_type);
        self.gga.observe(hdop_ok && satellites_ok && type_ok);
        trace!("{}", gga);
    }

    fn publish_rmc(&mut self, rmc: &RmcData) -> Option<GpsData> {
        if self.gga.age() {
            trace!("gga latch expired");
        }
        if !self.gga.open {
            trace!("rmc dropped: gga not open");
            return None;
        }

        let status_ok = matches!(
            rmc.status_of_fix,
            RmcStatusOfFix::Autonomous | RmcStatusOfFix::Differential
        );
        if !status_ok {
            trace!("rmc dropped: status no OK, status={}", rmc.status_of_fix);
            return None;
        }
        let Some((lat, lon)) = rmc.lat.zip(rmc.lon) else {
            trace!(
                "rmc dropped: missing position, status={}",
                rmc.status_of_fix
            );
            return None;
        };

        let raw_speed_knots = rmc.speed_over_ground.unwrap_or(0.0);
        let speed_knots =
            if !raw_speed_knots.is_finite() || raw_speed_knots < MIN_SPEED_THRESHOLD_KNOTS {
                0.0
            } else {
                raw_speed_knots
            };

        let true_course_deg = course_or_nan(rmc.true_course);
        let magnetic_course_deg = magnetic_course(rmc.true_course, rmc.magnetic_variation);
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

    if let Err(e) = configure_nmea_messages(&mut uart_gps).await {
        error!("failed to configure GPS: {}", e);
    }
    info!("waiting for GPS signal from satellites...");
    loop {
        reader.read_and_produce(&mut uart_gps, sender).await;
    }
}

async fn configure_nmea_messages<U: embedded_io_async::Write>(
    uart: &mut U,
) -> Result<(), U::Error> {
    trace!("setting GPS module...");
    // wait for the NEO-6M to stabilize after powering on
    Timer::after(Duration::from_millis(500)).await;

    // disables GLL, GSA, GSV and VTG on UART2 ports
    // keeps only RMC and GGA active (1 Hz by default)
    let cmds: [&[u8]; 4] = [
        b"$PUBX,40,GLL,0,0,0,0,0,0*5C\r\n",
        b"$PUBX,40,GSA,0,0,0,0,0,0*4E\r\n",
        b"$PUBX,40,GSV,0,0,0,0,0,0*59\r\n",
        b"$PUBX,40,VTG,0,0,0,0,0,0*5E\r\n",
    ];

    for cmd in cmds {
        uart.write_all(cmd).await?;
        uart.flush().await?;
        Timer::after(Duration::from_millis(50)).await;
    }
    info!("GPS module configured!");
    Ok(())
}
