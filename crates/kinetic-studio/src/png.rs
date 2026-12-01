//! Minimal PNG encoder using uncompressed zlib blocks.
//!
//! The Studio only needs a self-contained image format for rendered previews.
//! Stored deflate blocks keep the encoder small and dependency-free while still
//! producing standards-compliant PNG files.

use std::sync::OnceLock;

/// Maximum image dimension accepted by the encoder.
pub const MAX_PNG_DIMENSION: u32 = 2_048;
/// Maximum pixel count accepted by the encoder.
pub const MAX_PNG_PIXELS: u32 = 4_194_304;

/// A PNG encoding error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PngError {
    pub message: String,
}

impl PngError {
    fn new(message: impl Into<String>) -> PngError {
        PngError {
            message: message.into(),
        }
    }
}

impl std::fmt::Display for PngError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for PngError {}

/// Encodes RGB pixels into a PNG byte stream.
pub fn encode_rgb(width: u32, height: u32, pixels: &[u8]) -> Result<Vec<u8>, PngError> {
    if width == 0 || height == 0 {
        return Err(PngError::new("PNG dimensions must be positive"));
    }
    if width > MAX_PNG_DIMENSION || height > MAX_PNG_DIMENSION {
        return Err(PngError::new("PNG dimensions exceed the limit"));
    }
    if width.saturating_mul(height) > MAX_PNG_PIXELS {
        return Err(PngError::new("PNG pixel count exceeds the limit"));
    }
    let expected = width as usize * height as usize * 3;
    if pixels.len() != expected {
        return Err(PngError::new(format!(
            "pixel buffer has {} bytes, expected {}",
            pixels.len(),
            expected
        )));
    }
    let mut raw = Vec::with_capacity(expected + height as usize);
    for row in 0..height as usize {
        raw.push(0);
        let start = row * width as usize * 3;
        raw.extend_from_slice(&pixels[start..start + width as usize * 3]);
    }
    let compressed = zlib_stored(&raw);
    let mut png = Vec::with_capacity(compressed.len() + 64);
    png.extend_from_slice(&[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    write_chunk(&mut png, b"IHDR", &ihdr);
    write_chunk(&mut png, b"IDAT", &compressed);
    write_chunk(&mut png, b"IEND", &[]);
    Ok(png)
}

fn write_chunk(output: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    output.extend_from_slice(&(data.len() as u32).to_be_bytes());
    output.extend_from_slice(kind);
    output.extend_from_slice(data);
    let mut crc_input = Vec::with_capacity(4 + data.len());
    crc_input.extend_from_slice(kind);
    crc_input.extend_from_slice(data);
    output.extend_from_slice(&crc32(&crc_input).to_be_bytes());
}

fn zlib_stored(data: &[u8]) -> Vec<u8> {
    let mut output = Vec::with_capacity(data.len() + data.len() / 65_535 * 5 + 16);
    output.push(0x78);
    output.push(0x01);
    if data.is_empty() {
        output.extend_from_slice(&[0x01, 0x00, 0x00, 0xff, 0xff]);
    } else {
        let mut offset = 0usize;
        while offset < data.len() {
            let length = (data.len() - offset).min(65_535);
            let final_block = offset + length >= data.len();
            output.push(if final_block { 1 } else { 0 });
            output.push((length & 0xff) as u8);
            output.push((length >> 8) as u8);
            let complement = !(length as u16);
            output.push((complement & 0xff) as u8);
            output.push((complement >> 8) as u8);
            output.extend_from_slice(&data[offset..offset + length]);
            offset += length;
        }
    }
    output.extend_from_slice(&adler32(data).to_be_bytes());
    output
}

/// Standard PNG CRC-32.
pub fn crc32(data: &[u8]) -> u32 {
    static TABLE: OnceLock<[u32; 256]> = OnceLock::new();
    let table = TABLE.get_or_init(|| {
        let mut table = [0u32; 256];
        for (index, slot) in table.iter_mut().enumerate() {
            let mut value = index as u32;
            for _ in 0..8 {
                value = if value & 1 != 0 {
                    0xedb8_8320 ^ (value >> 1)
                } else {
                    value >> 1
                };
            }
            *slot = value;
        }
        table
    });
    let mut crc = 0xffff_ffffu32;
    for &byte in data {
        crc = table[((crc ^ byte as u32) & 0xff) as usize] ^ (crc >> 8);
    }
    crc ^ 0xffff_ffff
}

/// zlib Adler-32.
pub fn adler32(data: &[u8]) -> u32 {
    let mut a = 1u32;
    let mut b = 0u32;
    for &byte in data {
        a = (a + byte as u32) % 65_521;
        b = (b + a) % 65_521;
    }
    (b << 16) | a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_checksums() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
        assert_eq!(adler32(b"Wikipedia"), 0x11e6_0398);
        assert_eq!(crc32(b""), 0);
        assert_eq!(adler32(b""), 1);
    }

    #[test]
    fn encodes_valid_png_header() {
        let pixels = vec![255u8; 4 * 3 * 3];
        let png = encode_rgb(4, 3, &pixels).expect("png");
        assert_eq!(&png[..8], &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
        assert_eq!(&png[12..16], b"IHDR");
        assert_eq!(
            u32::from_be_bytes(png[16..20].try_into().expect("width")),
            4
        );
        assert_eq!(
            u32::from_be_bytes(png[20..24].try_into().expect("height")),
            3
        );
        assert_eq!(png[24], 8);
        assert_eq!(png[25], 2);
        assert!(png.windows(4).any(|window| window == b"IDAT"));
        assert!(png.ends_with(&[0, 0, 0, 0, b'I', b'E', b'N', b'D', 0xae, 0x42, 0x60, 0x82]));
    }

    #[test]
    fn rejects_bad_dimensions_and_buffers() {
        assert!(encode_rgb(0, 4, &[]).is_err());
        assert!(encode_rgb(4, 0, &[]).is_err());
        assert!(encode_rgb(MAX_PNG_DIMENSION + 1, 1, &[]).is_err());
        assert!(encode_rgb(2, 2, &[0; 11]).is_err());
        assert!(encode_rgb(2, 2, &[0; 12]).is_ok());
    }

    #[test]
    fn encoding_is_deterministic() {
        let pixels: Vec<u8> = (0..30 * 20 * 3).map(|index| (index * 7) as u8).collect();
        let first = encode_rgb(30, 20, &pixels).expect("first");
        let second = encode_rgb(30, 20, &pixels).expect("second");
        assert_eq!(first, second);
    }

    #[test]
    fn stored_blocks_round_trip_boundaries() {
        for length in [0usize, 1, 65_535, 65_536, 130_000] {
            let data = vec![0x5au8; length];
            let encoded = zlib_stored(&data);
            assert_eq!(encoded[0], 0x78);
            assert_eq!(encoded[1], 0x01);
            let trailing =
                u32::from_be_bytes(encoded[encoded.len() - 4..].try_into().expect("adler"));
            assert_eq!(trailing, adler32(&data));
        }
    }
}
