use super::*;
use axum::body::to_bytes;
use std::{
    fs,
    path::PathBuf,
    process::Command,
    time::{Duration, UNIX_EPOCH},
};

const A: &str = "0000000f--fffffffffe";
const B: &str = "00000010--0000000000";

struct Recordings(PathBuf);

impl Recordings {
    fn new() -> Self {
        let id = getrandom::u64().unwrap();
        let path = std::env::temp_dir().join(format!("carrot-range-{id:016x}"));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn add(&self, segment: &str, files: &[(&str, &[u8])], end: u64) {
        let folder = self.0.join(segment);
        fs::create_dir(&folder).unwrap();
        for (name, bytes) in files {
            let path = folder.join(name);
            fs::write(&path, bytes).unwrap();
            let file = fs::File::open(path).unwrap();
            file.set_modified(UNIX_EPOCH + Duration::from_secs(end))
                .unwrap();
        }
    }

    fn source(&self) -> Dashcam {
        Dashcam::new(self.0.join(""))
    }

    /// Unpack with the system's own programs, as the driver's computer would.
    fn unpack(&self, program: &str, arguments: &[&str], archive: &[u8]) -> PathBuf {
        let out = self.0.join("unpacked");
        fs::create_dir(&out).unwrap();
        let path = self.0.join("archive");
        fs::write(&path, archive).unwrap();
        let mut command = Command::new(program);
        command.args(arguments).arg(&path).current_dir(&out);
        assert!(command.status().unwrap().success());
        out
    }
}

impl Drop for Recordings {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

fn day(recordings: &Recordings) {
    let camera = [0xa5; 513];
    recordings.add(
        &format!("{A}--0"),
        &[
            ("fcamera.hevc", &camera),
            ("qcamera.ts", b"small"),
            ("rlog.zst", b"log"),
        ],
        10_060,
    );
    recordings.add(&format!("{A}--1"), &[("rlog.zst", b"more")], 10_120);
    recordings.add(&format!("{B}--0"), &[("rlog.zst", b"later")], 20_060);
    recordings.add(&format!("{B}--1"), &[("rlog.zst", b"last")], 30_000);
}

#[test]
fn only_complete_ranges_of_offered_kinds_are_accepted() {
    let read = |query: &str| parse(Some(query.into()));
    let (start, end, kinds) = read("start=5&end=6&kinds=rlog%2Cfront").unwrap();
    assert_eq!((start, end), (5, 6));
    assert!(kinds == [DashcamKind::Rlog, DashcamKind::Front]);
    for query in [
        "",
        "start=5&end=6",
        "start=6&end=6&kinds=rlog",
        "start=-5&end=6&kinds=rlog",
        "start=5&end=253402268400&kinds=rlog",
        "start=5&end=6&kinds=",
        "start=5&end=6&kinds=rlog,rlog",
        "start=5&end=6&kinds=driver",
        "start=5&start=4&end=6&kinds=rlog",
        "start=5&end=6&kinds=rlog&all=true",
    ] {
        assert!(read(query).is_none(), "{query}");
    }
}

#[tokio::test]
async fn the_preview_names_trips_gaps_and_missing_files() {
    let recordings = Recordings::new();
    day(&recordings);
    let query = "start=10030&end=20050&kinds=front,wide,video,rlog";
    let preview = preview(recordings.source(), Some(query.into()))
        .await
        .unwrap();
    assert_eq!((preview.segments, preview.files), (3, 5));
    assert_eq!(preview.bytes, 513 + 5 + 3 + 4 + 5);
    let span = |start, end| DashcamSpan { start, end };
    assert_eq!(
        preview.included,
        [span(10_000, 10_120), span(20_000, 20_060)]
    );
    assert_eq!(preview.gaps, [span(10_120, 20_000)]);
    let missing: Vec<_> = preview.missing.iter().map(|item| item.segments).collect();
    assert_eq!(missing, [2, 3, 2]);
}

#[tokio::test]
async fn the_archive_holds_every_trip_and_reports_what_disappeared() {
    let recordings = Recordings::new();
    day(&recordings);
    let query = "start=10030&end=20050&kinds=rlog,front,video";
    let range = Range::read(recordings.source(), Some(query.into()))
        .await
        .unwrap();
    // The device removes its oldest recordings while a long download runs.
    fs::remove_file(recordings.0.join(format!("{A}--1/rlog.zst"))).unwrap();
    let response = archive::serve_range(range, false).unwrap();
    let name = response.headers()["content-disposition"].to_str().unwrap();
    assert_eq!(
        name,
        "attachment; filename=\"carrot-19700101-114710_19700101-143410-KST.tar\""
    );
    assert!(!response.headers().contains_key("content-length"));
    let bytes = to_bytes(response.into_body(), usize::MAX).await.unwrap();
    assert_eq!(bytes.len() % 512, 0);
    let out = recordings.unpack("tar", &["-xf"], &bytes);
    let read = |name: &str| fs::read(out.join(name)).unwrap();
    assert_eq!(read(&format!("{A}--0/fcamera.hevc")), [0xa5; 513]);
    assert_eq!(read(&format!("{A}--0/qcamera.ts")), b"small");
    assert_eq!(read(&format!("{B}--0/rlog.zst")), b"later");
    assert!(!out.join(format!("{A}--1")).exists());
    let modified = out.join(format!("{A}--0/rlog.zst")).metadata().unwrap();
    assert_eq!(
        modified.modified().unwrap(),
        UNIX_EPOCH + Duration::from_secs(10_060)
    );

    let manifest: Value = serde_json::from_slice(&read("manifest.json")).unwrap();
    assert_eq!(manifest["kinds"], json!(["road", "qcamera", "rlog"]));
    assert_eq!(
        manifest["omittedWhileStreaming"],
        json!([{"segment": format!("{A}--1"), "kind": "rlog", "file": "rlog.zst"}])
    );
    assert_eq!(
        manifest["missing"],
        json!({"road": 2, "qcamera": 2, "rlog": 1})
    );
    assert_eq!(
        manifest["segments"][1],
        json!({"segment": format!("{A}--1"), "startEpoch": 10_060, "endEpoch": 10_120,
            "files": {}, "missing": ["road", "qcamera", "rlog"]})
    );
    assert_eq!(
        manifest["gaps"],
        json!([{"startEpoch": 10_060, "endEpoch": 20_000}])
    );
    assert_eq!(
        (&manifest["fileCount"], &manifest["bytes"]),
        (&json!(4), &json!(526))
    );
}

#[tokio::test]
async fn an_empty_range_is_not_a_download() {
    let recordings = Recordings::new();
    day(&recordings);
    let query = || Some("start=1&end=2&kinds=rlog".to_owned());
    let empty = preview(recordings.source(), query()).await.unwrap();
    assert_eq!((empty.files, empty.gaps.len()), (0, 1));
    let error = attachment(recordings.source(), query(), false).await;
    assert!(matches!(error, Err(ErrorCode::NotFound)));
}

#[tokio::test]
async fn picked_segments_become_a_zip_that_other_programs_read() {
    let recordings = Recordings::new();
    day(&recordings);
    let source = recordings.source();
    let revision = source
        .segments(A.into(), 0, 10, false)
        .await
        .unwrap()
        .revision;
    let query = format!("revision={revision}&all=true");
    let stamp = super::super::download::preview(source.clone(), A.into(), Some(query.clone()))
        .await
        .unwrap()
        .stamp;
    let get = async |kinds: &str, head| {
        let query = format!("{query}&stamp={stamp}&kinds={kinds}");
        super::super::download::attachment(source.clone(), A.into(), Some(query), head)
            .await
            .unwrap()
    };
    let response = get("video,rlog,front", false).await;
    let headers = response.headers().clone();
    assert_eq!(headers["content-type"], "application/zip");
    assert_eq!(
        headers["content-disposition"],
        format!("attachment; filename=\"{A}--0-1.zip\"")
    );
    let bytes = to_bytes(response.into_body(), usize::MAX).await.unwrap();
    assert_eq!(headers["content-length"], bytes.len().to_string());
    let head = get("video,rlog,front", true).await;
    assert_eq!(head.headers()["content-length"], bytes.len().to_string());

    let check = "import sys, zipfile; z = zipfile.ZipFile(sys.argv[1]); assert z.testzip() is None; \
        assert {i.date_time for i in z.infolist()} == {(1980, 1, 1, 0, 0, 0)}; z.extractall()";
    let out = recordings.unpack("python3", &["-I", "-c", check], &bytes);
    let read = |name: &str| fs::read(out.join(name)).unwrap();
    assert_eq!(read(&format!("{A}--0--fcamera.hevc")), [0xa5; 513]);
    assert_eq!(read(&format!("{A}--1--rlog.zst")), b"more");
    assert_eq!(fs::read_dir(&out).unwrap().count(), 4);

    let single = get("front", false).await;
    assert_eq!(single.headers()["content-type"], "application/octet-stream");
}
