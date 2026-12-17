use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use flate2::Compression;
use flate2::write::GzEncoder;

fn main() {
    println!("cargo:rerun-if-changed=src/page.html");
    let page = fs::read("src/page.html").expect("read src/page.html");
    let out_dir = env::var_os("OUT_DIR").expect("OUT_DIR");
    let dest = Path::new(&out_dir).join("page.html.gz");
    let file = File::create(dest).expect("create page.html.gz");
    let mut encoder = GzEncoder::new(file, Compression::best());
    encoder.write_all(&page).expect("compress page.html");
    encoder.finish().expect("finish page.html.gz");
}
