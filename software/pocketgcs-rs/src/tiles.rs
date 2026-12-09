use crate::geo::deg2num;
use std::collections::{HashMap, HashSet, VecDeque};
use std::fs;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread;

#[derive(Clone, Eq, PartialEq, Hash)]
struct TileKey {
    src: String,
    z: u8,
    x: i64,
    y: i64,
}

struct TileInner {
    cache: HashMap<TileKey, Vec<u8>>, // 256*256*4 RGBA
    order: VecDeque<TileKey>,
    queued: HashSet<TileKey>,
    pending_tx: std::sync::mpsc::Sender<TileKey>,
}

pub struct TileCache {
    base_dir: PathBuf,
    inner: Arc<Mutex<TileInner>>,
}

impl TileCache {
    pub fn new(base_dir: PathBuf, allow_net: bool) -> Self {
        let _ = fs::create_dir_all(&base_dir);
        let (tx, rx) = std::sync::mpsc::channel::<TileKey>();
        let inner = Arc::new(Mutex::new(TileInner {
            cache: HashMap::new(),
            order: VecDeque::new(),
            queued: HashSet::new(),
            pending_tx: tx,
        }));

        if allow_net {
            let inner_bg = Arc::clone(&inner);
            let dir_bg = base_dir.clone();
            thread::spawn(move || {
                while let Ok(key) = rx.recv() {
                    Self::download_and_store(&dir_bg, &inner_bg, &key);
                    if let Ok(mut g) = inner_bg.lock() {
                        g.queued.remove(&key);
                    }
                }
            });
        } else {
            thread::spawn(move || while rx.recv().is_ok() {});
        }

        Self { base_dir, inner }
    }

    fn tile_path(base_dir: &PathBuf, key: &TileKey) -> PathBuf {
        base_dir
            .join(&key.src)
            .join(key.z.to_string())
            .join(key.x.to_string())
            .join(format!("{}.img", key.y))
    }

    fn tile_url(key: &TileKey) -> String {
        if key.src == "osm" {
            format!("https://tile.openstreetmap.org/{}/{}/{}.png", key.z, key.x, key.y)
        } else {
            format!(
                "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{}/{}/{}",
                key.z, key.y, key.x
            )
        }
    }

    fn decode_256_rgba(bytes: &[u8]) -> Option<Vec<u8>> {
        let img = image::load_from_memory(bytes).ok()?;
        let rgba = if img.width() == 256 && img.height() == 256 {
            img.to_rgba8()
        } else {
            img.resize_exact(256, 256, image::imageops::FilterType::Triangle)
                .to_rgba8()
        };
        Some(rgba.into_raw())
    }

    fn insert_cache(inner: &Arc<Mutex<TileInner>>, key: TileKey, rgba: Vec<u8>) {
        if let Ok(mut g) = inner.lock() {
            if !g.cache.contains_key(&key) {
                g.order.push_back(key.clone());
                if g.order.len() > 96 {
                    if let Some(old) = g.order.pop_front() {
                        g.cache.remove(&old);
                    }
                }
            }
            g.cache.insert(key, rgba);
        }
    }

    fn download_and_store(base_dir: &PathBuf, inner: &Arc<Mutex<TileInner>>, key: &TileKey) {
        let p = Self::tile_path(base_dir, key);
        if p.exists() {
            if let Ok(bytes) = fs::read(&p) {
                if let Some(rgba) = Self::decode_256_rgba(&bytes) {
                    Self::insert_cache(inner, key.clone(), rgba);
                    return;
                }
            }
        }
        let url = Self::tile_url(key);
        let out = Command::new("curl")
            .args(["-fsSL", "--max-time", "4", "-A", "PocketGCS/2.0 (RaspberryPi Handheld)", &url])
            .stdin(Stdio::null())
            .stderr(Stdio::null())
            .output();
        if let Ok(r) = out {
            let data = r.stdout;
            if r.status.success() && data.len() > 256 {
                if let Some(rgba) = Self::decode_256_rgba(&data) {
                    if let Some(parent) = p.parent() {
                        let _ = fs::create_dir_all(parent);
                    }
                    let _ = fs::write(&p, &data);
                    Self::insert_cache(inner, key.clone(), rgba);
                }
            }
        }
    }

    pub fn get_tile(&self, src: &str, z: u8, x: i64, y: i64) -> Option<Vec<u8>> {
        let n = 1_i64 << z;
        if y < 0 || y >= n {
            return None;
        }
        let xw = ((x % n) + n) % n;
        let key = TileKey {
            src: src.to_string(),
            z,
            x: xw,
            y,
        };
        if let Ok(g) = self.inner.lock() {
            if let Some(v) = g.cache.get(&key) {
                return Some(v.clone());
            }
        }
        let p = Self::tile_path(&self.base_dir, &key);
        if p.exists() {
            if let Ok(bytes) = fs::read(&p) {
                if let Some(rgba) = Self::decode_256_rgba(&bytes) {
                    Self::insert_cache(&self.inner, key, rgba.clone());
                    return Some(rgba);
                }
            }
        }
        if let Ok(mut g) = self.inner.lock() {
            if !g.queued.contains(&key) && g.queued.len() < 48 {
                g.queued.insert(key.clone());
                let _ = g.pending_tx.send(key);
            }
        }
        None
    }

    pub fn precache_area(&self, src: &str, lat: f64, lon: f64, zooms: &[u8]) -> usize {
        let mut count = 0;
        for &z in zooms {
            let (fx, fy) = deg2num(lat, lon, z);
            let tx = fx.floor() as i64;
            let ty = fy.floor() as i64;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let n = 1_i64 << z;
                    let yy = ty + dy;
                    if yy < 0 || yy >= n {
                        continue;
                    }
                    let xx = (((tx + dx) % n) + n) % n;
                    let key = TileKey {
                        src: src.to_string(),
                        z,
                        x: xx,
                        y: yy,
                    };
                    let p = Self::tile_path(&self.base_dir, &key);
                    if !p.exists() {
                        Self::download_and_store(&self.base_dir, &self.inner, &key);
                        if p.exists() {
                            count += 1;
                        }
                    }
                }
            }
        }
        count
    }
}
