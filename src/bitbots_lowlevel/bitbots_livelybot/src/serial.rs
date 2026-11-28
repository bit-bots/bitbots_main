//! Serial ports (raw mode via termios) and their discovery through sysfs.

use std::{
    fs::{File, OpenOptions},
    io,
    os::{fd::AsRawFd, unix::fs::OpenOptionsExt},
    path::Path,
};

use anyhow::{Context as _, Result, bail};

fn baud_constant(baudrate: u32) -> Result<libc::speed_t> {
    Ok(match baudrate {
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        460800 => libc::B460800,
        921600 => libc::B921600,
        1000000 => libc::B1000000,
        2000000 => libc::B2000000,
        3000000 => libc::B3000000,
        4000000 => libc::B4000000,
        other => bail!("Unsupported baud rate {other}"),
    })
}

/// Opens a serial port in raw mode (8N1, no flow control). Reads return after at most one second without data
/// (like the one second timeout of the original), returning 0 bytes.
pub fn open_raw(path: &str, baudrate: u32) -> Result<File> {
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY)
        .open(path)
        .with_context(|| format!("Cannot open serial port {path}"))?;
    let fd = file.as_raw_fd();
    let speed = baud_constant(baudrate)?;
    // SAFETY: plain termios calls on a valid file descriptor
    unsafe {
        let mut tio: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut tio) != 0 {
            return Err(io::Error::last_os_error()).with_context(|| format!("tcgetattr {path}"));
        }
        libc::cfmakeraw(&mut tio);
        tio.c_cflag |= libc::CLOCAL | libc::CREAD;
        tio.c_cflag &= !(libc::CSTOPB | libc::PARENB | libc::CRTSCTS);
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 10; // deciseconds
        libc::cfsetispeed(&mut tio, speed);
        libc::cfsetospeed(&mut tio, speed);
        if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
            return Err(io::Error::last_os_error()).with_context(|| format!("tcsetattr {path}"));
        }
        libc::tcflush(fd, libc::TCIOFLUSH);
    }
    Ok(file)
}

/// USB vendor and product id of a tty device (e.g. `/dev/ttyACM0`), read from sysfs. The ids are looked up in the
/// device directory and its parents (the interface and the USB device).
pub fn usb_vid_pid(device: &str) -> Option<(u16, u16)> {
    let name = Path::new(device).file_name()?.to_str()?;
    let base = Path::new("/sys/class/tty").join(name).join("device");
    for dir in [base.clone(), base.join(".."), base.join("../..")] {
        let read =
            |f: &str| std::fs::read_to_string(dir.join(f)).ok().and_then(|s| u16::from_str_radix(s.trim(), 16).ok());
        if let (Some(vid), Some(pid)) = (read("idVendor"), read("idProduct")) {
            return Some((vid, pid));
        }
    }
    None
}

/// Devices whose path starts with `prefix` (e.g. `/dev/ttyACM`), sorted by name like the original
/// (`/dev/ttyACM10` sorts before `/dev/ttyACM2`)
pub fn list_ports(prefix: &str) -> Vec<String> {
    let (dir, name) = prefix.rsplit_once('/').unwrap_or((".", prefix));
    let dir = if dir.is_empty() { "/" } else { dir };
    let mut ports: Vec<String> = std::fs::read_dir(dir)
        .map(|entries| {
            entries
                .flatten()
                .filter_map(|e| e.file_name().into_string().ok())
                .filter(|f| f.starts_with(name))
                .map(|f| format!("{dir}/{f}"))
                .collect()
        })
        .unwrap_or_default();
    ports.sort();
    ports
}
