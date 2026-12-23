// SPDX-License-Identifier: Apache-2.0
//! Safe persistence helpers: atomic file writes (`tmp` + `sync_all` + `rename`)
//! and bounded FIFO 100-line rotation for `collisionData.txt`.

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

pub const MAX_COLLISION_LINES: usize = 100;

/// Atomically replaces `path` by writing a sibling temp file, calling `sync_all`,
/// and renaming over the target.
pub fn write_atomic(path: &Path, data: &[u8]) -> io::Result<()> {
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid target path"))?;
    let tmp_path: PathBuf = parent.join(format!(".{file_name}.tmp.{}", std::process::id()));

    {
        let mut f = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&tmp_path)?;
        f.write_all(data)?;
        f.sync_all()?;
    }

    fs::rename(&tmp_path, path)?;
    if let Ok(dir) = File::open(parent) {
        let _ = dir.sync_all();
    }
    Ok(())
}

/// Appends one line to a bounded FIFO log (`collisionData.txt`), keeping at most `max_lines`
/// newest entries and persisting atomically.
pub fn append_fifo_line(path: &Path, line: &str, max_lines: usize) -> io::Result<usize> {
    if max_lines == 0 {
        return Ok(0);
    }
    let clean = line.replace(['\r', '\n'], " ");
    let mut lines: Vec<String> = match fs::read_to_string(path) {
        Ok(content) => content.lines().map(ToOwned::to_owned).collect(),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Vec::new(),
        Err(e) => return Err(e),
    };
    lines.push(clean);
    if lines.len() > max_lines {
        let drop_n = lines.len() - max_lines;
        lines.drain(0..drop_n);
    }
    let mut out = String::new();
    for l in &lines {
        out.push_str(l);
        out.push('\n');
    }
    write_atomic(path, out.as_bytes())?;
    Ok(lines.len())
}
