use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use flate2::Compression;
use flate2::write::GzEncoder;

fn strip_delimited(input: &str, open: &str, close: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(start) = rest.find(open) {
        out.push_str(&rest[..start]);
        let after_open = &rest[start + open.len()..];
        if let Some(end) = after_open.find(close) {
            rest = &after_open[end + close.len()..];
        } else {
            rest = "";
            break;
        }
    }
    out.push_str(rest);
    out
}

fn minify_lines(input: &str, strip_full_line_slashes: bool) -> String {
    let mut out = String::with_capacity(input.len());
    for line in input.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || (strip_full_line_slashes && trimmed.starts_with("//")) {
            continue;
        }
        out.push_str(trimmed);
        out.push('\n');
    }
    out
}

fn minify_html(src: &str) -> String {
    let Some(script_open) = src.find("<script>") else {
        let cleaned = strip_delimited(src, "<!--", "-->");
        return minify_lines(&cleaned, false);
    };
    let head_and_body = &src[..script_open];
    let after_open = &src[script_open + "<script>".len()..];
    let Some(script_close) = after_open.find("</script>") else {
        let cleaned = strip_delimited(src, "<!--", "-->");
        return minify_lines(&cleaned, false);
    };
    let script = &after_open[..script_close];
    let tail = &after_open[script_close + "</script>".len()..];

    let head_no_html_comments = strip_delimited(head_and_body, "<!--", "-->");
    let head_clean = if let Some(style_open) = head_no_html_comments.find("<style>")
        && let Some(style_rel_close) = head_no_html_comments[style_open..].find("</style>")
    {
        let style_end = style_open + style_rel_close;
        let mut s = String::with_capacity(head_no_html_comments.len());
        s.push_str(&head_no_html_comments[..style_open]);
        s.push_str(&strip_delimited(
            &head_no_html_comments[style_open..style_end],
            "/*",
            "*/",
        ));
        s.push_str(&head_no_html_comments[style_end..]);
        s
    } else {
        head_no_html_comments
    };

    let mut out = String::with_capacity(src.len());
    out.push_str(&minify_lines(&head_clean, false));
    out.push_str("<script>\n");
    out.push_str(&minify_lines(script, true));
    out.push_str("</script>\n");
    out.push_str(&minify_lines(&strip_delimited(tail, "<!--", "-->"), false));
    out
}

fn main() {
    println!("cargo:rerun-if-changed=src/page.html");
    let page = fs::read_to_string("src/page.html").expect("read src/page.html");
    let minified = minify_html(&page);
    let out_dir = env::var_os("OUT_DIR").expect("OUT_DIR");
    let dest = Path::new(&out_dir).join("page.html.gz");
    let file = File::create(dest).expect("create page.html.gz");
    let mut encoder = GzEncoder::new(file, Compression::best());
    encoder
        .write_all(minified.as_bytes())
        .expect("compress page.html");
    encoder.finish().expect("finish page.html.gz");
}
