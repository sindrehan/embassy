//! I2C suspension against the FXOS8700CQ on I2C0 (PTD2 = SCL, PTD3 = SDA, address 0x1C): pin
//! isolation, rejected transfers while suspended, and a working bus after resuming.
#![no_std]
#![no_main]

teleprobe_meta::target!(b"frdm-kl82z");

use embassy_executor::Spawner;
use embassy_nxp::i2c::{Config, Error, I2c, InterruptHandler};
use embassy_nxp::{bind_interrupts, pac, peripherals};
use embassy_nxp_mkl82z7_tests as _;
use embassy_time::Duration;

bind_interrupts!(struct Irqs {
    I2C0 => InterruptHandler<peripherals::I2C0>;
});

const FXOS8700: u8 = 0x1C;
const REG_WHO_AM_I: u8 = 0x0D;
const WHO_AM_I: u8 = 0xC7;

fn connected(pullup: bool) {
    for pin in [2, 3] {
        let pcr = pac::PORTD.pcr(pin).read();
        assert_eq!(pcr.mux().to_bits(), 7);
        assert!(pcr.ode());
        assert_eq!(pcr.pe(), pullup);
    }
    assert!(pac::I2C0.c1().read().iicen());
}

fn pins_isolated() {
    for pin in [2, 3] {
        let pcr = pac::PORTD.pcr(pin).read();
        assert_eq!(pcr.mux().to_bits(), 0);
        assert!(!pcr.ode());
        assert!(!pcr.pe());
        assert!(!pac::GPIOD.pddr().read().pdd(pin));
    }
}

fn isolated() {
    pins_isolated();
    assert!(!pac::I2C0.c1().read().iicen());
}

#[embassy_executor::main(executor = "embassy_nxp::executor::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p = embassy_nxp::init(Default::default());
    let mut i2c0 = p.I2C0;
    let mut scl = p.PTD2;
    let mut sda = p.PTD3;

    for pullup in [true, false] {
        let mut config = Config::default();
        config.timeout = Duration::from_millis(5);
        config.internal_pullup = pullup;
        let mut i2c = I2c::new(i2c0.reborrow(), scl.reborrow(), sda.reborrow(), Irqs, config);
        let mut id = [0u8; 1];

        for _ in 0..3 {
            assert!(!i2c.is_suspended());
            connected(pullup);
            i2c.write_read(FXOS8700, &[REG_WHO_AM_I], &mut id).await.unwrap();
            assert_eq!(id[0], WHO_AM_I);

            i2c.suspend();
            i2c.suspend();
            assert!(i2c.is_suspended());
            isolated();
            assert_eq!(
                i2c.write_read(FXOS8700, &[REG_WHO_AM_I], &mut id).await,
                Err(Error::Suspended)
            );
            assert_eq!(i2c.blocking_read(FXOS8700, &mut id), Err(Error::Suspended));
            assert_eq!(i2c.recover_bus(), Err(Error::Suspended));
            isolated();

            i2c.resume();
            i2c.resume();
            id[0] = 0;
            i2c.blocking_write_read(FXOS8700, &[REG_WHO_AM_I], &mut id).unwrap();
            assert_eq!(id[0], WHO_AM_I);
        }

        // Dropping a suspended driver leaves the pins isolated and the peripheral reusable.
        i2c.suspend();
        drop(i2c);
        pins_isolated();
    }

    defmt::info!("i2c suspend passed");
    embassy_nxp_mkl82z7_tests::pass()
}
