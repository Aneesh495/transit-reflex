use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;

/// Parsed HTTP/1.1 request with bounded header and body limits.
#[derive(Debug, Clone)]
pub struct HttpRequest {
    pub method: String,
    pub path: String,
    pub query: BTreeMap<String, String>,
    pub headers: BTreeMap<String, String>,
    pub body: Vec<u8>,
}

impl HttpRequest {
    /// Reads a single HTTP/1.1 request from `stream`, enforcing a 4 MiB body cap.
    pub fn read_from(stream: &mut TcpStream) -> std::io::Result<Self> {
        let mut reader = BufReader::new(stream.try_clone()?);
        let mut request_line = String::new();
        let n = reader.read_line(&mut request_line)?;
        if n == 0 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::UnexpectedEof,
                "connection closed before request line",
            ));
        }
        let parts: Vec<&str> = request_line.trim_end().split_whitespace().collect();
        if parts.len() < 2 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "malformed HTTP request line",
            ));
        }
        let method = parts[0].to_ascii_uppercase();
        let raw_target = parts[1];
        let (path, query) = split_path_query(raw_target);

        let mut headers = BTreeMap::new();
        loop {
            let mut line = String::new();
            let read = reader.read_line(&mut line)?;
            if read == 0 || line == "\r\n" || line == "\n" {
                break;
            }
            if let Some((k, v)) = line.split_once(':') {
                headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
            }
            if headers.len() > 64 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "too many HTTP headers",
                ));
            }
        }

        let content_len: usize = headers
            .get("content-length")
            .and_then(|s| s.parse::<usize>().ok())
            .unwrap_or(0);
        if content_len > 4 * 1024 * 1024 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "HTTP body exceeds 4 MiB limit",
            ));
        }
        let mut body = vec![0u8; content_len];
        if content_len > 0 {
            reader.read_exact(&mut body)?;
        }

        Ok(Self {
            method,
            path,
            query,
            headers,
            body,
        })
    }

    pub fn is_websocket_upgrade(&self) -> bool {
        self.headers
            .get("upgrade")
            .map(|v| v.eq_ignore_ascii_case("websocket"))
            .unwrap_or(false)
    }
}

fn split_path_query(raw: &str) -> (String, BTreeMap<String, String>) {
    let mut query = BTreeMap::new();
    if let Some((p, q)) = raw.split_once('?') {
        for pair in q.split('&') {
            if let Some((k, v)) = pair.split_once('=') {
                query.insert(k.to_string(), v.to_string());
            }
        }
        (p.to_string(), query)
    } else {
        (raw.to_string(), query)
    }
}

/// Writes an HTTP/1.1 response with explicit content type and CORS/cache headers.
pub fn write_http_response(
    stream: &mut TcpStream,
    status_code: u16,
    status_text: &str,
    content_type: &str,
    extra_headers: &[(&str, &str)],
    body: &[u8],
) -> std::io::Result<()> {
    let mut head = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\nCache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\n",
        status_code,
        status_text,
        content_type,
        body.len()
    );
    for (k, v) in extra_headers {
        head.push_str(&format!("{}: {}\r\n", k, v));
    }
    head.push_str("\r\n");
    stream.write_all(head.as_bytes())?;
    if !body.is_empty() {
        stream.write_all(body)?;
    }
    stream.flush()
}

pub fn write_json_response<T: serde::Serialize>(
    stream: &mut TcpStream,
    status_code: u16,
    value: &T,
) -> std::io::Result<()> {
    let status_text = match status_code {
        200 => "OK",
        400 => "Bad Request",
        404 => "Not Found",
        405 => "Method Not Allowed",
        _ => "Internal Server Error",
    };
    let bytes = serde_json::to_vec(value).unwrap_or_else(|_| b"{}".to_vec());
    write_http_response(
        stream,
        status_code,
        status_text,
        "application/json; charset=utf-8",
        &[],
        &bytes,
    )
}
