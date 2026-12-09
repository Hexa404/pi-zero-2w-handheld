use std::collections::HashMap;
use std::path::{Path, PathBuf};
#[cfg(target_os = "linux")]
use std::process::{Command, Stdio};
use std::sync::mpsc::{self, Sender};
use std::thread;
use std::time::{Duration, Instant};

pub struct AudioAlert {
    tx: Sender<String>,
    last_spoken: HashMap<String, Instant>,
    pub enabled: bool,
}

impl AudioAlert {
    pub fn new(enabled: bool, hw_audio: bool) -> Self {
        let (tx, rx) = mpsc::channel::<String>();
        let sounds_dir = Self::locate_sounds_dir();
        if hw_audio {
            thread::spawn(move || {
                while let Ok(clip) = rx.recv() {
                    let wav = sounds_dir.join(format!("{}.wav", clip));
                    if wav.exists() {
                        #[cfg(target_os = "linux")]
                        {
                            let _ = Command::new("aplay")
                                .arg("-q")
                                .arg(&wav)
                                .stdin(Stdio::null())
                                .stdout(Stdio::null())
                                .stderr(Stdio::null())
                                .status();
                        }
                    }
                }
            });
        } else {
            thread::spawn(move || while rx.recv().is_ok() {});
        }
        Self {
            tx,
            last_spoken: HashMap::new(),
            enabled,
        }
    }

    fn locate_sounds_dir() -> PathBuf {
        let opt = Path::new("/opt/pocketgcs/sounds");
        if opt.is_dir() {
            return opt.to_path_buf();
        }
        PathBuf::from("assets/sounds")
    }

    pub fn play(&mut self, clip: &str, cooldown_secs: u64) {
        if !self.enabled {
            return;
        }
        let now = Instant::now();
        if let Some(prev) = self.last_spoken.get(clip) {
            if now.duration_since(*prev) < Duration::from_secs(cooldown_secs) {
                return;
            }
        }
        self.last_spoken.insert(clip.to_string(), now);
        let _ = self.tx.send(clip.to_string());
    }

    pub fn play_mode(&mut self, mode: &str) {
        let clip = match mode.to_uppercase().as_str() {
            "MANUAL" => "mode_manual",
            "STABILIZE" => "mode_stabilize",
            "FBWA" => "mode_fbwa",
            "LOITER" => "mode_loiter",
            "AUTO" => "mode_auto",
            "RTL" => "mode_rtl",
            "GUIDED" => "mode_guided",
            "QLOITER" => "mode_qloiter",
            "QRTL" => "mode_qrtl",
            "ALT_HOLD" => "mode_alt_hold",
            _ => return,
        };
        self.play(clip, 1);
    }
}
