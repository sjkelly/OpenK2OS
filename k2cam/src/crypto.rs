//! Pure-Rust WebRTC crypto provider for `str0m` (`dimpl` DTLS + RustCrypto SRTP/STUN).
//!
//! Replaces `str0m-rust-crypto` (whose `dimpl/rcgen` dependency pulled in the entire
//! C/CMake `aws-lc-sys` BoringSSL library alongside RustCrypto) with a self-contained
//! pure-Rust P-256 self-signed X.509 v3 DER certificate generator + `dimpl` (`rust-crypto`)
//! + RustCrypto AES-CM/AES-GCM/SHA-1/SHA-256 providers.

use std::sync::Arc;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use aes::cipher::{Array, BlockCipherEncrypt, KeyInit as AesKeyInit};
use aes_gcm::aead::{Aead, Payload};
use aes_gcm::{Aes128Gcm, Aes256Gcm, Nonce};
use ctr::cipher::{KeyIvInit, StreamCipher};
use ecdsa::signature::hazmat::PrehashSigner;
use ecdsa::{Signature, SigningKey};
use hmac::{Hmac, Mac};
use p256::NistP256;
use sha1::{Digest as Sha1Digest, Sha1};
use sha2::Sha256;
use str0m_proto::crypto::dtls::{
    DtlsCert, DtlsImplError, DtlsInstance, DtlsOutput, DtlsProvider, ProtocolVersion,
};
use str0m_proto::crypto::{
    AeadAes128Gcm, AeadAes128GcmCipher, AeadAes256Gcm, AeadAes256GcmCipher,
    Aes128CmSha1_80Cipher, CryptoError, CryptoProvider, DtlsVersion, Sha1HmacProvider,
    Sha1Provider, Sha256Provider, SrtpProvider, SupportedAeadAes128Gcm, SupportedAeadAes256Gcm,
    SupportedAes128CmSha1_80,
};

type Aes128Ctr = ctr::Ctr128BE<aes::Aes128>;
type HmacSha1 = Hmac<Sha1>;

/// Return the pure-Rust `str0m` [`CryptoProvider`] (zero C/OpenSSL/aws-lc dependencies).
pub fn default_provider() -> CryptoProvider {
    static SRTP: PureRustSrtpProvider = PureRustSrtpProvider;
    static SHA1_HMAC: PureRustSha1HmacProvider = PureRustSha1HmacProvider;
    static SHA1: PureRustSha1Provider = PureRustSha1Provider;
    static SHA256: PureRustSha256Provider = PureRustSha256Provider;
    static DTLS: PureRustDtlsProvider = PureRustDtlsProvider;

    CryptoProvider {
        srtp_provider: &SRTP,
        sha1_hmac_provider: &SHA1_HMAC,
        sha1_provider: &SHA1,
        sha256_provider: &SHA256,
        dtls_provider: &DTLS,
    }
}

// ============================================================================
// Pure-Rust Self-Signed P-256 X.509 v3 DER + PKCS#8 DER Certificate Generator
// ============================================================================

const OID_EC_PUBLIC_KEY: &[u8] = &[0x06, 0x07, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x02, 0x01];
const OID_PRIME256V1: &[u8] = &[0x06, 0x08, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x03, 0x01, 0x07];
const OID_ECDSA_WITH_SHA256: &[u8] = &[0x06, 0x08, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x04, 0x03, 0x02];
const OID_ORG_NAME: &[u8] = &[0x06, 0x03, 0x55, 0x04, 0x0A];
const OID_COMMON_NAME: &[u8] = &[0x06, 0x03, 0x55, 0x04, 0x03];
const OID_BASIC_CONSTRAINTS: &[u8] = &[0x06, 0x03, 0x55, 0x1D, 0x13];

fn fill_os_random(buf: &mut [u8]) -> bool {
    let mut off = 0usize;
    while off < buf.len() {
        let rc = unsafe {
            libc::getrandom(
                buf[off..].as_mut_ptr().cast::<libc::c_void>(),
                buf.len() - off,
                0,
            )
        };
        if rc > 0 {
            off += rc as usize;
        } else if rc < 0 {
            if std::io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            return false;
        } else {
            return false;
        }
    }
    true
}

fn der_tlv(tag: u8, value: &[u8]) -> Vec<u8> {
    let len = value.len();
    let mut out = Vec::with_capacity(len + 5);
    out.push(tag);
    if len < 0x80 {
        out.push(len as u8);
    } else if len <= 0xFF {
        out.push(0x81);
        out.push(len as u8);
    } else {
        out.push(0x82);
        out.push((len >> 8) as u8);
        out.push((len & 0xFF) as u8);
    }
    out.extend_from_slice(value);
    out
}

fn der_seq(parts: &[&[u8]]) -> Vec<u8> {
    let total: usize = parts.iter().map(|p| p.len()).sum();
    let mut body = Vec::with_capacity(total);
    for p in parts {
        body.extend_from_slice(p);
    }
    der_tlv(0x30, &body)
}

fn der_bit_string(bytes: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(bytes.len() + 1);
    body.push(0x00); // 0 unused trailing bits
    body.extend_from_slice(bytes);
    der_tlv(0x03, &body)
}

fn der_integer_positive(bytes: &[u8]) -> Vec<u8> {
    let mut start = 0usize;
    while start + 1 < bytes.len() && bytes[start] == 0 {
        start += 1;
    }
    let slice = &bytes[start..];
    if slice[0] & 0x80 != 0 {
        let mut padded = Vec::with_capacity(slice.len() + 1);
        padded.push(0x00);
        padded.extend_from_slice(slice);
        der_tlv(0x02, &padded)
    } else {
        der_tlv(0x02, slice)
    }
}

/// Convert Unix seconds to `YYMMDDHHMMSSZ` DER `UTCTime` (RFC 5280, valid 1950..=2049).
fn der_utc_time(unix_secs: i64) -> Vec<u8> {
    let days = unix_secs.div_euclid(86_400);
    let rem = unix_secs.rem_euclid(86_400);
    let hour = rem / 3600;
    let min = (rem % 3600) / 60;
    let sec = rem % 60;

    // Howard Hinnant civil_from_days algorithm
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + if month <= 2 { 1 } else { 0 };

    let s = format!(
        "{:02}{:02}{:02}{:02}{:02}{:02}Z",
        year.rem_euclid(100),
        month,
        day,
        hour,
        min,
        sec
    );
    der_tlv(0x17, s.as_bytes())
}

fn der_rdn(oid: &[u8], value: &str) -> Vec<u8> {
    let utf8 = der_tlv(0x0C, value.as_bytes());
    let atv = der_seq(&[oid, &utf8]);
    der_tlv(0x31, &atv)
}

/// Generate a fresh self-signed P-256 X.509 v3 DTLS certificate and PKCS#8 DER private key.
pub fn generate_self_signed_p256_cert() -> Option<DtlsCert> {
    // 1. Sample a cryptographically random P-256 scalar via Linux `getrandom(2)`.
    let mut scalar = [0u8; 32];
    let signing_key = loop {
        if !fill_os_random(&mut scalar) {
            return None;
        }
        if let Ok(k) = SigningKey::<NistP256>::from_slice(&scalar) {
            break k;
        }
    };

    let pub_point = signing_key.verifying_key().to_sec1_point(false);
    let pub_bytes = pub_point.as_bytes(); // 65 bytes: 0x04 || X || Y

    // 2. Build PKCS#8 DER `PrivateKeyInfo` (RFC 5958 wrapping RFC 5915 `ECPrivateKey`).
    let ec_ver = der_tlv(0x02, &[0x01]);
    let ec_priv = der_tlv(0x04, &scalar);
    let ec_pub_bs = der_bit_string(pub_bytes);
    let ec_pub_ctx = der_tlv(0xA1, &ec_pub_bs);
    let ec_private_key = der_seq(&[&ec_ver, &ec_priv, &ec_pub_ctx]);

    let pkcs8_ver = der_tlv(0x02, &[0x00]);
    let ec_alg_id = der_seq(&[OID_EC_PUBLIC_KEY, OID_PRIME256V1]);
    let pkcs8_priv_octets = der_tlv(0x04, &ec_private_key);
    let private_key_der = der_seq(&[&pkcs8_ver, &ec_alg_id, &pkcs8_priv_octets]);

    // 3. Unique 16-byte positive serial number (required for Firefox WebRTC compatibility).
    let mut serial = [0u8; 16];
    if !fill_os_random(&mut serial) {
        return None;
    }
    serial[0] = (serial[0] & 0x7F) | 0x01;

    // 4. Validity window: [now - 1d, now + 365d] once NTP is synced, or a broad
    //    2024..2035 window if the embedded RTC is still at 1970 pre-NTP boot.
    let now_unix = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    const Y2025: i64 = 1_735_689_600; // 2025-01-01T00:00:00Z
    const Y2024: i64 = 1_704_067_200; // 2024-01-01T00:00:00Z
    const Y2035: i64 = 2_051_222_400; // 2035-01-01T00:00:00Z
    let (not_before_ts, not_after_ts) = if now_unix >= Y2025 && now_unix < 2_493_072_000 {
        (now_unix - 86_400, now_unix + 365 * 86_400)
    } else {
        (Y2024, Y2035)
    };

    // 5. Build X.509 v3 `TBSCertificate`.
    let version_v3 = der_tlv(0xA0, &der_tlv(0x02, &[0x02]));
    let serial_der = der_integer_positive(&serial);
    let sig_alg = der_seq(&[OID_ECDSA_WITH_SHA256]);
    let rdn_org = der_rdn(OID_ORG_NAME, "DTLS");
    let rdn_cn = der_rdn(OID_COMMON_NAME, "DTLS Peer");
    let name = der_seq(&[&rdn_org, &rdn_cn]);
    let nb = der_utc_time(not_before_ts);
    let na = der_utc_time(not_after_ts);
    let validity = der_seq(&[&nb, &na]);
    let spki = der_seq(&[&ec_alg_id, &ec_pub_bs]);

    // End-entity BasicConstraints (critical, cA=FALSE -> empty SEQUENCE)
    let bc_val = der_tlv(0x04, &der_seq(&[]));
    let bc_ext = der_seq(&[OID_BASIC_CONSTRAINTS, &[0x01, 0x01, 0xFF], &bc_val]);
    let extensions = der_tlv(0xA3, &der_seq(&[&bc_ext]));

    let tbs_der = der_seq(&[
        &version_v3,
        &serial_der,
        &sig_alg,
        &name,
        &validity,
        &name,
        &spki,
        &extensions,
    ]);

    // 6. Sign SHA-256(TBSCertificate) with ECDSA P-256 and wrap final DER `Certificate`.
    let digest = Sha256::digest(&tbs_der);
    let sig: Signature<NistP256> = signing_key.sign_prehash(&digest).ok()?;
    let sig_bits = der_bit_string(sig.to_der().as_bytes());
    let cert_der = der_seq(&[&tbs_der, &sig_alg, &sig_bits]);

    Some(DtlsCert {
        certificate: cert_der,
        private_key: private_key_der,
    })
}

// ============================================================================
// DTLS Provider (`dimpl` pure-RustCrypto backend)
// ============================================================================

#[derive(Debug)]
struct PureRustDtlsProvider;

impl DtlsProvider for PureRustDtlsProvider {
    fn generate_certificate(&self) -> Option<DtlsCert> {
        generate_self_signed_p256_cert()
    }

    fn new_dtls(
        &self,
        cert: &DtlsCert,
        now: Instant,
        dtls_version: DtlsVersion,
        mtu: Option<usize>,
    ) -> Result<Box<dyn DtlsInstance>, CryptoError> {
        let dimpl_cert = dimpl::DtlsCertificate {
            certificate: cert.certificate.clone(),
            private_key: cert.private_key.clone(),
        };

        let mut builder = dimpl::Config::builder().use_server_cookie(false);
        if let Some(mtu) = mtu {
            builder = builder.mtu(mtu);
        }
        if self.is_test() {
            builder = builder.dangerously_set_rng_seed(42);
        }

        let config = builder
            .build()
            .map_err(|e| CryptoError::Other(format!("dimpl config creation failed: {e}")))?;
        let config = Arc::new(config);
        let dtls = match dtls_version {
            DtlsVersion::Dtls12 => dimpl::Dtls::new_12(config, dimpl_cert, now),
            DtlsVersion::Dtls13 => dimpl::Dtls::new_13(config, dimpl_cert, now),
            DtlsVersion::Auto => dimpl::Dtls::new_auto(config, dimpl_cert, now),
            _ => {
                return Err(CryptoError::Other(format!(
                    "Unsupported DTLS version: {dtls_version}"
                )));
            }
        };

        Ok(Box::new(PureRustDtlsInstance { dtls }))
    }
}

struct PureRustDtlsInstance {
    dtls: dimpl::Dtls,
}

impl std::fmt::Debug for PureRustDtlsInstance {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PureRustDtlsInstance").finish()
    }
}

impl DtlsInstance for PureRustDtlsInstance {
    fn set_active(&mut self, active: bool) {
        self.dtls.set_active(active);
    }

    fn handle_packet(&mut self, packet: &[u8]) -> Result<(), DtlsImplError> {
        self.dtls.handle_packet(packet)
    }

    fn poll_output<'a>(&mut self, buf: &'a mut [u8]) -> DtlsOutput<'a> {
        self.dtls.poll_output(buf)
    }

    fn handle_timeout(&mut self, now: Instant) -> Result<(), DtlsImplError> {
        self.dtls.handle_timeout(now)
    }

    fn send_application_data(&mut self, data: &[u8]) -> Result<usize, DtlsImplError> {
        self.dtls.send_application_data(data)
    }

    fn is_active(&self) -> bool {
        self.dtls.is_active()
    }

    fn protocol_version(&self) -> Option<ProtocolVersion> {
        self.dtls.protocol_version()
    }

    fn is_closing(&self) -> bool {
        self.dtls.is_closing()
    }

    fn is_closed(&self) -> bool {
        self.dtls.is_closed()
    }

    fn close(&mut self) -> Result<(), DtlsImplError> {
        self.dtls.close()
    }
}

// ============================================================================
// SRTP Ciphers & SHA-1 / SHA-256 Providers (RustCrypto)
// ============================================================================

struct PureRustAes128CmSha1_80Cipher {
    key: [u8; 16],
}

impl std::fmt::Debug for PureRustAes128CmSha1_80Cipher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PureRustAes128CmSha1_80Cipher").finish()
    }
}

impl Aes128CmSha1_80Cipher for PureRustAes128CmSha1_80Cipher {
    fn encrypt(
        &mut self,
        iv: &[u8; 16],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<(), CryptoError> {
        let mut cipher = Aes128Ctr::new(&self.key.into(), iv.into());
        output[..input.len()].copy_from_slice(input);
        cipher.apply_keystream(&mut output[..input.len()]);
        Ok(())
    }

    fn decrypt(
        &mut self,
        iv: &[u8; 16],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<(), CryptoError> {
        self.encrypt(iv, input, output)
    }
}

struct PureRustAeadAes128GcmCipher {
    cipher: Aes128Gcm,
}

impl std::fmt::Debug for PureRustAeadAes128GcmCipher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PureRustAeadAes128GcmCipher").finish()
    }
}

impl AeadAes128GcmCipher for PureRustAeadAes128GcmCipher {
    fn encrypt(
        &mut self,
        iv: &[u8; AeadAes128Gcm::IV_LEN],
        aad: &[u8],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<(), CryptoError> {
        assert!(aad.len() >= 12);
        let nonce = Nonce::from(*iv);
        let ciphertext = self
            .cipher
            .encrypt(&nonce, Payload { msg: input, aad })
            .map_err(|e| CryptoError::Other(format!("AES-128-GCM encrypt failed: {e:?}")))?;
        output[..ciphertext.len()].copy_from_slice(&ciphertext);
        Ok(())
    }

    fn decrypt(
        &mut self,
        iv: &[u8; AeadAes128Gcm::IV_LEN],
        aads: &[&[u8]],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<usize, CryptoError> {
        assert!(input.len() >= AeadAes128Gcm::TAG_LEN);
        let nonce = Nonce::from(*iv);
        let aad_vec: Vec<u8>;
        let aad = if aads.len() == 1 {
            aads[0]
        } else {
            aad_vec = aads.concat();
            &aad_vec
        };
        let plaintext = self
            .cipher
            .decrypt(&nonce, Payload { msg: input, aad })
            .map_err(|e| CryptoError::Other(format!("AES-128-GCM decrypt failed: {e:?}")))?;
        output[..plaintext.len()].copy_from_slice(&plaintext);
        Ok(plaintext.len())
    }
}

struct PureRustAeadAes256GcmCipher {
    cipher: Aes256Gcm,
}

impl std::fmt::Debug for PureRustAeadAes256GcmCipher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PureRustAeadAes256GcmCipher").finish()
    }
}

impl AeadAes256GcmCipher for PureRustAeadAes256GcmCipher {
    fn encrypt(
        &mut self,
        iv: &[u8; AeadAes256Gcm::IV_LEN],
        aad: &[u8],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<(), CryptoError> {
        assert!(aad.len() >= 12);
        let nonce = Nonce::from(*iv);
        let ciphertext = self
            .cipher
            .encrypt(&nonce, Payload { msg: input, aad })
            .map_err(|e| CryptoError::Other(format!("AES-256-GCM encrypt failed: {e:?}")))?;
        output[..ciphertext.len()].copy_from_slice(&ciphertext);
        Ok(())
    }

    fn decrypt(
        &mut self,
        iv: &[u8; AeadAes256Gcm::IV_LEN],
        aads: &[&[u8]],
        input: &[u8],
        output: &mut [u8],
    ) -> Result<usize, CryptoError> {
        assert!(input.len() >= AeadAes256Gcm::TAG_LEN);
        let nonce = Nonce::from(*iv);
        let aad_vec: Vec<u8>;
        let aad = if aads.len() == 1 {
            aads[0]
        } else {
            aad_vec = aads.concat();
            &aad_vec
        };
        let plaintext = self
            .cipher
            .decrypt(&nonce, Payload { msg: input, aad })
            .map_err(|e| CryptoError::Other(format!("AES-256-GCM decrypt failed: {e:?}")))?;
        output[..plaintext.len()].copy_from_slice(&plaintext);
        Ok(plaintext.len())
    }
}

#[derive(Debug)]
struct PureRustSupportedAes128CmSha1_80;
impl SupportedAes128CmSha1_80 for PureRustSupportedAes128CmSha1_80 {
    fn create_cipher(&self, key: [u8; 16], _encrypt: bool) -> Box<dyn Aes128CmSha1_80Cipher> {
        Box::new(PureRustAes128CmSha1_80Cipher { key })
    }
}

#[derive(Debug)]
struct PureRustSupportedAeadAes128Gcm;
impl SupportedAeadAes128Gcm for PureRustSupportedAeadAes128Gcm {
    fn create_cipher(&self, key: [u8; 16], _encrypt: bool) -> Box<dyn AeadAes128GcmCipher> {
        Box::new(PureRustAeadAes128GcmCipher {
            cipher: Aes128Gcm::new(&key.into()),
        })
    }
}

#[derive(Debug)]
struct PureRustSupportedAeadAes256Gcm;
impl SupportedAeadAes256Gcm for PureRustSupportedAeadAes256Gcm {
    fn create_cipher(&self, key: [u8; 32], _encrypt: bool) -> Box<dyn AeadAes256GcmCipher> {
        Box::new(PureRustAeadAes256GcmCipher {
            cipher: Aes256Gcm::new(&key.into()),
        })
    }
}

#[derive(Debug)]
struct PureRustSrtpProvider;

impl SrtpProvider for PureRustSrtpProvider {
    fn aes_128_cm_sha1_80(&self) -> &'static dyn SupportedAes128CmSha1_80 {
        &PureRustSupportedAes128CmSha1_80
    }

    fn aead_aes_128_gcm(&self) -> &'static dyn SupportedAeadAes128Gcm {
        &PureRustSupportedAeadAes128Gcm
    }

    fn aead_aes_256_gcm(&self) -> &'static dyn SupportedAeadAes256Gcm {
        &PureRustSupportedAeadAes256Gcm
    }

    fn srtp_aes_128_ecb_round(&self, key: &[u8], input: &[u8], output: &mut [u8]) {
        assert_eq!(input.len(), 16);
        assert!(output.len() >= 32);
        let cipher = aes::Aes128::new(key.try_into().expect("valid AES-128 key length"));
        let mut block1 = Array::try_from(&input[0..16]).expect("AES block length");
        cipher.encrypt_block(&mut block1);
        output[0..16].copy_from_slice(&block1);
        let mut block2 = Array::from([0x10u8; 16]);
        cipher.encrypt_block(&mut block2);
        output[16..32].copy_from_slice(&block2);
    }

    fn srtp_aes_256_ecb_round(&self, key: &[u8], input: &[u8], output: &mut [u8]) {
        assert_eq!(input.len(), 16);
        assert!(output.len() >= 32);
        let cipher = aes::Aes256::new(key.try_into().expect("valid AES-256 key length"));
        let mut block1 = Array::try_from(&input[0..16]).expect("AES block length");
        cipher.encrypt_block(&mut block1);
        output[0..16].copy_from_slice(&block1);
        let mut block2 = Array::from([0x10u8; 16]);
        cipher.encrypt_block(&mut block2);
        output[16..32].copy_from_slice(&block2);
    }
}

#[derive(Debug)]
struct PureRustSha1Provider;
impl Sha1Provider for PureRustSha1Provider {
    fn sha1(&self, data: &[u8]) -> [u8; 20] {
        Sha1::digest(data).into()
    }
}

#[derive(Debug)]
struct PureRustSha1HmacProvider;
impl Sha1HmacProvider for PureRustSha1HmacProvider {
    fn sha1_hmac(&self, key: &[u8], payloads: &[&[u8]]) -> [u8; 20] {
        let mut mac = HmacSha1::new_from_slice(key).expect("HMAC key");
        for payload in payloads {
            mac.update(payload);
        }
        mac.finalize().into_bytes().into()
    }
}

#[derive(Debug)]
struct PureRustSha256Provider;
impl Sha256Provider for PureRustSha256Provider {
    fn sha256(&self, data: &[u8]) -> [u8; 32] {
        Sha256::digest(data).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn self_signed_p256_cert_loads_in_dimpl_and_has_unique_serials() {
        let c1 = generate_self_signed_p256_cert().expect("cert 1");
        let c2 = generate_self_signed_p256_cert().expect("cert 2");
        assert_ne!(c1.certificate, c2.certificate);
        assert_ne!(c1.private_key, c2.private_key);
        assert_eq!(c1.certificate[0], 0x30);
        assert_eq!(c1.private_key[0], 0x30);

        // Verify dimpl's RustCrypto key loader accepts our PKCS#8 DER key cleanly.
        let dimpl_prov = dimpl::crypto::rust_crypto::default_provider();
        assert!(dimpl_prov.key_provider.load_private_key(&c1.private_key).is_ok());

        // Verify UTCTime formatting on a known epoch (2025-01-01T00:00:00Z).
        assert_eq!(der_utc_time(1_735_689_600), [0x17, 13, b'2', b'5', b'0', b'1', b'0', b'1', b'0', b'0', b'0', b'0', b'0', b'0', b'Z']);
    }
}
