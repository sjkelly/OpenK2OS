//! Path-traversal-safe LRU cache for decoded PNG/JPEG G-code thumbnails.

use std::collections::{HashMap, VecDeque};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};

use crate::fb::{decode_jpeg_rgba, decode_png_rgba, Canvas, Rect};

pub const DEFAULT_GCODES_DIR: &str = "/mnt/UDISK/printer_data_mainline/gcodes";
pub const DEFAULT_THUMB_CACHE_MAX: usize = 24;
const MAX_THUMB_BYTES: usize = 2 * 1024 * 1024;

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct CacheKey {
    rel_path: String,
    w: u32,
    h: u32,
}

/// Decodes and caches G-code `.thumbs/*.png|jpg` directly from local `gcodes` storage.
pub struct ThumbCache {
    gcodes_dir: PathBuf,
    max_entries: usize,
    entries: HashMap<CacheKey, Option<Canvas>>,
    order: VecDeque<CacheKey>,
    sim_thumbs: HashMap<String, Canvas>,
}

impl ThumbCache {
    pub fn new(gcodes_dir: impl Into<PathBuf>, max_entries: usize) -> Self {
        Self {
            gcodes_dir: gcodes_dir.into(),
            max_entries: max_entries.max(1),
            entries: HashMap::new(),
            order: VecDeque::new(),
            sim_thumbs: HashMap::new(),
        }
    }

    pub fn insert_synthetic(&mut self, rel_path: impl Into<String>, canvas: Canvas) {
        self.sim_thumbs.insert(rel_path.into(), canvas);
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Reject absolute paths, NUL bytes, backslashes, or `..` traversal.
    pub fn sanitize_rel_path(rel_path: &str) -> Option<PathBuf> {
        let trimmed = rel_path.trim();
        if trimmed.is_empty() || trimmed.contains('\0') || trimmed.contains('\\') {
            return None;
        }
        let mut clean = PathBuf::new();
        for comp in Path::new(trimmed).components() {
            match comp {
                Component::Normal(p) => clean.push(p),
                Component::CurDir => {}
                Component::ParentDir | Component::RootDir | Component::Prefix(_) => return None,
            }
        }
        if clean.as_os_str().is_empty() {
            None
        } else {
            Some(clean)
        }
    }

    pub fn get_or_load(&mut self, rel_path: &str, w: u32, h: u32) -> Option<&Canvas> {
        let w = w.max(1);
        let h = h.max(1);
        let key = CacheKey {
            rel_path: rel_path.to_string(),
            w,
            h,
        };
        if self.entries.contains_key(&key) {
            if let Some(pos) = self.order.iter().position(|k| k == &key) {
                self.order.remove(pos);
            }
            self.order.push_back(key.clone());
            return self.entries.get(&key).and_then(|v| v.as_ref());
        }

        let loaded = self.load_and_fit(rel_path, w, h);
        while self.entries.len() >= self.max_entries {
            if let Some(oldest) = self.order.pop_front() {
                self.entries.remove(&oldest);
            } else {
                break;
            }
        }
        self.order.push_back(key.clone());
        self.entries.insert(key.clone(), loaded);
        self.entries.get(&key).and_then(|v| v.as_ref())
    }

    fn load_and_fit(&self, rel_path: &str, w: u32, h: u32) -> Option<Canvas> {
        if let Some(synth) = self.sim_thumbs.get(rel_path) {
            return Some(fit_canvas(synth, w, h));
        }
        let clean = Self::sanitize_rel_path(rel_path)?;
        let full = self.gcodes_dir.join(clean);
        let meta = fs::metadata(&full).ok()?;
        if !meta.is_file() || meta.len() as usize > MAX_THUMB_BYTES {
            return None;
        }
        let mut f = File::open(&full).ok()?;
        let mut bytes = Vec::with_capacity((meta.len() as usize).min(MAX_THUMB_BYTES));
        f.read_to_end(&mut bytes).ok()?;

        let decoded = if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
            decode_png_rgba(&bytes).ok()?
        } else if bytes.starts_with(&[0xff, 0xd8]) {
            decode_jpeg_rgba(&bytes).ok()?
        } else {
            return None;
        };
        Some(fit_canvas(&decoded, w, h))
    }
}

fn fit_canvas(src: &Canvas, w: u32, h: u32) -> Canvas {
    if src.width == w && src.height == h {
        return src.clone();
    }
    let mut out = Canvas::new_filled(w, h, 0x0000_0000);
    out.blit_fit(src, Rect::new(0, 0, w as i32, h as i32));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn thumb_cache_loads_png_jpeg_rejects_traversal_and_evicts_lru() {
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("k2screen-thumbs-{}-{seed}", std::process::id()));
        let thumbs = tmp.join(".thumbs");
        fs::create_dir_all(&thumbs).unwrap();

        let mut png_src = Canvas::new_filled(32, 16, 0xff22_88ff);
        png_src.fill_rect(4, 4, 24, 8, 0xffff_5500);
        png_src.save_png(thumbs.join("a.png")).unwrap();

        // Minimal valid 4x4 3-component JPEG
        let mut jpg = Vec::with_capacity(160);
        jpg.extend_from_slice(&[0xff, 0xd8, 0xff, 0xdb, 0x00, 0x43, 0x00]);
        jpg.extend_from_slice(&[0x10; 64]);
        jpg.extend_from_slice(&[
            0xff, 0xc0, 0x00, 0x11, 0x08, 0x00, 0x04, 0x00, 0x04, 0x03, 0x01, 0x11, 0x00, 0x02,
            0x11, 0x00, 0x03, 0x11, 0x00,
        ]);
        jpg.extend_from_slice(&[
            0xff, 0xc4, 0x00, 0x1f, 0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
            0x07, 0x08, 0x09, 0x0a, 0x0b,
        ]);
        jpg.extend_from_slice(&[
            0xff, 0xc4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ]);
        jpg.extend_from_slice(&[
            0xff, 0xda, 0x00, 0x0c, 0x03, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x00, 0x3f, 0x00,
            0x00, 0x7f, 0xff, 0xd9,
        ]);
        fs::write(thumbs.join("b.jpg"), &jpg).unwrap();
        fs::write(thumbs.join("bad.bin"), b"not-an-image").unwrap();

        let mut cache = ThumbCache::new(&tmp, 2);
        assert!(ThumbCache::sanitize_rel_path("../etc/passwd").is_none());
        assert!(ThumbCache::sanitize_rel_path("/abs/file.png").is_none());
        assert!(ThumbCache::sanitize_rel_path("").is_none());

        assert!(cache.get_or_load("../etc/passwd", 64, 64).is_none());
        assert!(cache.get_or_load(".thumbs/bad.bin", 64, 64).is_none());
        assert_eq!(cache.len(), 2);

        // Accessing .thumbs/a.png evicts oldest ("../etc/passwd"), leaving LRU len 2
        let a = cache.get_or_load(".thumbs/a.png", 64, 64).unwrap();
        assert_eq!((a.width, a.height), (64, 64));
        assert_eq!(cache.len(), 2);

        // Loading b.jpg evicts .thumbs/bad.bin
        let b = cache.get_or_load(".thumbs/b.jpg", 48, 48).unwrap();
        assert_eq!((b.width, b.height), (48, 48));

        // Synthetic thumb override works without disk file
        cache.insert_synthetic(".thumbs/synth.png", Canvas::new_filled(16, 16, 0xff00_ff00));
        let s = cache.get_or_load(".thumbs/synth.png", 32, 32).unwrap();
        assert_eq!(s.get_pixel(16, 16), Some(0xff00_ff00));

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn thumb_cache_loads_png_through_symlinked_gcodes_dir() {
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-thumbs-sym-{}-{seed}",
            std::process::id()
        ));
        let real_gcodes = tmp.join("printer_data/gcodes");
        let mainline_dir = tmp.join("printer_data_mainline");
        let symlink_gcodes = mainline_dir.join("gcodes");
        fs::create_dir_all(real_gcodes.join(".thumbs")).unwrap();
        fs::create_dir_all(&mainline_dir).unwrap();
        #[cfg(unix)]
        std::os::unix::fs::symlink("../printer_data/gcodes", &symlink_gcodes).unwrap();

        let mut png = Canvas::new_filled(24, 24, 0xff11_aa44);
        png.fill_rect(6, 6, 12, 12, 0xffff_ff00);
        png.save_png(real_gcodes.join(".thumbs/benchy-300x300.png"))
            .unwrap();

        let mut cache = ThumbCache::new(&symlink_gcodes, 4);
        let img = cache
            .get_or_load(".thumbs/benchy-300x300.png", 64, 64)
            .expect("thumbnail should load through symlinked gcodes dir");
        assert_eq!((img.width, img.height), (64, 64));
        assert!(cache.get_or_load("../etc/passwd", 64, 64).is_none());

        let _ = fs::remove_dir_all(&tmp);
    }
}
