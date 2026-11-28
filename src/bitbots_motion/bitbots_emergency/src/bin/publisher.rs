//! Emergency button (runs on the PC, port of the former C++ `EMERGENCY_NODE_PUBLISHER`).
//!
//! Publishes a heartbeat on `/heartbeat` every 100 ms: `true` while space is held down (the key repeat of the terminal
//! delivers spaces), `false` (stop) as soon as no or another key arrives. Connect to the robot first (see
//! `scripts/publisher.sh`).

use std::time::Duration;

use anyhow::{Result, bail};
use bitbots_core::{Node, Qos, msgs::std_msgs::Bool};

/// `/dev/tty` in non canonical mode without echo (reads return immediately); restores the settings on drop
struct Terminal {
    fd: libc::c_int,
    old: libc::termios,
}

impl Terminal {
    fn open() -> Result<Self> {
        // SAFETY: plain libc calls with a static path and a termios struct owned by this function
        unsafe {
            let fd = libc::open(c"/dev/tty".as_ptr(), libc::O_RDONLY | libc::O_NONBLOCK);
            if fd == -1 {
                bail!("Failed to open /dev/tty: {}", std::io::Error::last_os_error());
            }
            let mut old: libc::termios = std::mem::zeroed();
            libc::tcgetattr(fd, &mut old);
            let mut new = old;
            // Don't wait for enter and don't show the key in the terminal
            new.c_lflag &= !(libc::ICANON | libc::ECHO);
            new.c_cc[libc::VMIN] = 0;
            new.c_cc[libc::VTIME] = 0;
            libc::tcsetattr(fd, libc::TCSANOW, &new);
            Ok(Self { fd, old })
        }
    }

    /// Reads the pending input (like `read` of the original: the result is the byte count or -1)
    fn read(&self, buf: &mut [u8]) -> isize {
        // SAFETY: the buffer is valid for its length
        unsafe { libc::read(self.fd, buf.as_mut_ptr().cast(), buf.len()) }
    }
}

impl Drop for Terminal {
    fn drop(&mut self) {
        // SAFETY: restores the settings read in `open` on the still open descriptor
        unsafe {
            libc::tcsetattr(self.fd, libc::TCSANOW, &self.old);
            libc::close(self.fd);
        }
    }
}

/// The heartbeat value for the input of one cycle (`n` is the result of `read`): alive if the input contains a space,
/// stop if there was no input or only other keys. Unlike the original, a failed read (e.g. the terminal is gone) also
/// stops the robot (the original counted it as alive).
fn alive(input: &[u8], n: isize) -> bool {
    if n < 0 {
        return false;
    }
    let cnt = input.iter().take(n as usize).filter(|&&b| b != b' ').count() as isize;
    cnt != n
}

async fn run(node: Node) -> Result<()> {
    let publisher = node.publisher::<Bool>("/heartbeat", Qos::default().depth(1)).await?;
    tracing::warn!("Emergency button [SPACE] starting in 3s!");
    node.clock().sleep(Duration::from_secs(3)).await;
    tracing::warn!("Waiting for emergency button [SPACE]!");
    let terminal = Terminal::open()?;
    let mut timer = node.clock().interval(Duration::from_millis(100));
    let mut buf = [0u8; 64];
    loop {
        timer.tick().await;
        let n = terminal.read(&mut buf);
        let data = alive(&buf, n);
        if !data {
            tracing::warn!("Sending E-STOP signal!!!");
        }
        publisher.publish(&Bool { data })?;
    }
}

fn main() -> Result<()> {
    bitbots_core::run("emergency_node_publisher", run)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heartbeat_from_input() {
        // Space held: the key repeat delivered spaces
        assert!(alive(b"   ", 3));
        // No input (key released) or only other keys: stop
        assert!(!alive(b"", 0));
        assert!(!alive(b"ab", 2));
        // Mixed input is alive as long as there is at least one space
        assert!(alive(b" a", 2));
        // A read error stops
        assert!(!alive(b"", -1));
    }
}
