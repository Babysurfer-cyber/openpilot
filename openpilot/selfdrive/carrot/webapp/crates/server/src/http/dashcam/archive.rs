//! Stream selected catalog files without staging an archive on disk.
use super::{
    range::Range,
    zip::{self, Member},
};
use axum::{body::Body, http::header, response::Response};
use carrot_platform::{dashcam::DownloadFile, transfer::Transfer};
use carrot_protocol::ErrorCode;
use flate2::Crc;
use futures_util::stream::poll_fn;
use std::fs::File;
use std::io::{self, Read, Write};
use tokio::sync::mpsc;

const BLOCK: u64 = 512;
const END: u64 = 2 * BLOCK;
type Sender = mpsc::Sender<io::Result<Vec<u8>>>;

fn padding(size: u64) -> u64 {
    (BLOCK - size % BLOCK) % BLOCK
}

// POSIX ustar name and octal size fields. Never truncate an identifier.
fn fits(file: &DownloadFile) -> bool {
    file.segment.len() + 1 + file.name.len() <= 100 && file.size <= 0o77_777_777_777
}

fn tar_header(path: &str, size: u64, modified: u64) -> Vec<u8> {
    let mut block = vec![0; BLOCK as usize];
    let modified = if modified > 0o77_777_777_777 {
        0
    } else {
        modified
    };
    block[..path.len()].copy_from_slice(path.as_bytes());
    block[100..107].copy_from_slice(b"0000644");
    block[108..115].fill(b'0');
    block[116..123].fill(b'0');
    block[124..135].copy_from_slice(format!("{size:011o}").as_bytes());
    block[136..147].copy_from_slice(format!("{modified:011o}").as_bytes());
    block[148..156].fill(b' ');
    block[156] = b'0';
    block[257..263].copy_from_slice(b"ustar\0");
    block[263..265].copy_from_slice(b"00");
    let sum: u32 = block.iter().map(|&b| u32::from(b)).sum();
    block[148..156].copy_from_slice(format!("{sum:06o}\0 ").as_bytes());
    block
}

fn send(tx: &Sender, bytes: Vec<u8>) -> io::Result<()> {
    tx.blocking_send(Ok(bytes))
        .map_err(|_| io::ErrorKind::BrokenPipe.into())
}

// Transfer checks EOF and the source identity *after* flushing its writer.
// Keep the last chunk private until then, so a failed check can never fulfill
// Content-Length, even for an unframed single-file response.
struct VerifiedWriter<'a> {
    tx: &'a Sender,
    pending: Option<Vec<u8>>,
}

impl Write for VerifiedWriter<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if let Some(chunk) = self.pending.take() {
            send(self.tx, chunk)?;
        }
        self.pending = Some(bytes.to_vec());
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn copy_verified(tx: &Sender, transfer: Transfer<impl Read>) -> io::Result<()> {
    let mut writer = VerifiedWriter { tx, pending: None };
    transfer
        .copy_to(&mut writer, |_| !tx.is_closed())
        .map_err(|_| io::Error::other("incomplete dashcam download"))?;
    if let Some(chunk) = writer.pending {
        send(tx, chunk)?;
    }
    Ok(())
}

fn open(file: &DownloadFile) -> io::Result<Transfer<File>> {
    file.transfer()
        .map_err(|_| io::Error::other("dashcam source unavailable"))
}

struct Checksum(Crc);

impl Write for Checksum {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.update(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn members(files: &[DownloadFile]) -> Result<(Vec<Member>, u64), ErrorCode> {
    let mut offset = 0;
    let members = files
        .iter()
        .map(|file| {
            let member = Member {
                // The same name as a single download, so files stay apart after unpacking.
                name: format!("{}--{}", file.segment, file.name),
                size: file
                    .size
                    .try_into()
                    .map_err(|_| ErrorCode::InvalidRequest)?,
                crc: 0,
                stamp: zip::stamp(file.modified()),
                offset,
            };
            offset += zip::header(&member).len() as u64 + file.size;
            Ok(member)
        })
        .collect::<Result<_, _>>()?;
    Ok((members, offset))
}

fn write_zip(
    tx: &Sender,
    files: Vec<DownloadFile>,
    mut members: Vec<Member>,
    end: u64,
) -> io::Result<()> {
    for (file, member) in files.iter().zip(&mut members) {
        let mut checksum = Checksum(Crc::new());
        open(file)?
            .copy_to(&mut checksum, |_| !tx.is_closed())
            .map_err(|_| io::Error::other("incomplete dashcam download"))?;
        member.crc = checksum.0.sum();
        send(tx, zip::header(member))?;
        copy_verified(tx, open(file)?)?;
    }
    send(tx, zip::directory(&members, end))
}

fn stream(work: impl FnOnce(&Sender) -> io::Result<()> + Send + 'static) -> Body {
    // Only one queued chunk. Dropping the body also wakes a blocked sender.
    let (tx, mut rx) = mpsc::channel(1);
    tokio::task::spawn_blocking(move || {
        if let Err(error) = work(&tx) {
            let _ = tx.blocking_send(Err(error));
        }
    });
    Body::from_stream(poll_fn(move |cx| rx.poll_recv(cx)))
}

fn attachment(
    mime: &str,
    filename: &str,
    length: Option<u64>,
    body: Body,
) -> Result<Response, ErrorCode> {
    let mut response = Response::builder()
        .header(header::CONTENT_TYPE, mime)
        .header(
            header::CONTENT_DISPOSITION,
            format!("attachment; filename=\"{filename}\""),
        )
        .header(header::CACHE_CONTROL, "no-store")
        .header(header::X_CONTENT_TYPE_OPTIONS, "nosniff");
    if let Some(length) = length {
        response = response.header(header::CONTENT_LENGTH, length);
    }
    response.body(body).map_err(|_| ErrorCode::Unavailable)
}

/// One original file, or a ZIP that a phone opens without another app. The
/// recordings are compressed already, so it only stores them.
pub(super) fn serve(
    mut files: Vec<DownloadFile>,
    name: &str,
    head: bool,
) -> Result<Response, ErrorCode> {
    if files.len() == 1 {
        let file = files.remove(0);
        let (size, name) = (file.size, format!("{}--{}", file.segment, file.name));
        let body = if head {
            Body::empty()
        } else {
            stream(move |tx| copy_verified(tx, open(&file)?))
        };
        return attachment("application/octet-stream", &name, Some(size), body);
    }
    let (members, end) = members(&files)?;
    let length = end + zip::directory(&members, end).len() as u64;
    let body = if head {
        Body::empty()
    } else {
        stream(move |tx| write_zip(tx, files, members, end))
    };
    attachment(
        "application/zip",
        &format!("{name}.zip"),
        Some(length),
        body,
    )
}

/// Whole original segments with a manifest at the end. A long range streams for
/// so long that the device can remove its oldest files meanwhile. The manifest
/// names them instead of failing the download.
pub(super) fn serve_range(range: Range, head: bool) -> Result<Response, ErrorCode> {
    let files = range.plan.segments.iter().flat_map(|item| &item.files);
    if files.clone().next().is_none() {
        return Err(ErrorCode::NotFound);
    }
    if files.clone().any(|file| !fits(file)) {
        return Err(ErrorCode::InvalidRequest);
    }
    let name = range.filename();
    let body = if head {
        Body::empty()
    } else {
        stream(move |tx| write_range(tx, range))
    };
    attachment("application/x-tar", &name, None, body)
}

fn write_range(tx: &Sender, mut range: Range) -> io::Result<()> {
    let mut omitted = Vec::new();
    for item in &mut range.plan.segments {
        for file in std::mem::take(&mut item.files) {
            if tx.is_closed() {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            let Ok(transfer) = open(&file) else {
                omitted.push(file);
                continue;
            };
            let path = format!("{}/{}", file.segment, file.name);
            send(tx, tar_header(&path, file.size, file.modified()))?;
            copy_verified(tx, transfer)?;
            send(tx, vec![0; padding(file.size) as usize])?;
            item.files.push(file);
        }
    }
    let mut manifest = range.manifest(&omitted);
    let size = manifest.len() as u64;
    send(tx, tar_header("manifest.json", size, 0))?;
    manifest.resize((size + padding(size) + END) as usize, 0);
    send(tx, manifest)
}

#[cfg(test)]
mod tests;
