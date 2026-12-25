// Copyright 2018 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

mod qcow_raw_file;
mod refcount;
mod vec_cache;

use std::cmp::max;
use std::cmp::min;
use std::collections::VecDeque;
use std::fs::File;
use std::io;
use std::io::Read;
use std::io::Seek;
use std::io::SeekFrom;
use std::io::Write;
use std::mem::size_of;
use std::path::PathBuf;
use std::str;

use base::error;
use base::AsRawDescriptor;
use base::AsRawDescriptors;
use base::FileAllocate;
use base::FileReadWriteAtVolatile;
use base::FileSetLen;
use base::FileSync;
use base::PunchHole;
use base::RawDescriptor;
use base::VolatileMemory;
use base::VolatileSlice;
use base::WriteZeroesAt;
use cros_async::Executor;
use libc::EINVAL;
use libc::ENOSPC;
use remain::sorted;
use sync::Mutex;
use thiserror::Error;

use crate::asynchronous::DiskFlush;
use crate::open_disk_file;
use crate::qcow::qcow_raw_file::QcowRawFile;
use crate::qcow::refcount::RefCount;
use crate::qcow::vec_cache::CacheMap;
use crate::qcow::vec_cache::Cacheable;
use crate::qcow::vec_cache::VecCache;
use crate::AsyncDisk;
use crate::AsyncDiskFileWrapper;
use crate::DiskFile;
use crate::zstd_ffi as zstd;
use crate::DiskFileParams;
use crate::DiskGetLen;
use crate::ToAsyncDisk;

#[sorted]
#[derive(Error, Debug)]
pub enum Error {
    #[error("backing file io error: {0}")]
    BackingFileIo(io::Error),
    #[error("backing file open error: {0}")]
    BackingFileOpen(Box<crate::Error>),
    #[error("backing file name is too long: {0} bytes over")]
    BackingFileTooLong(usize),
    #[error("compressed blocks not supported")]
    CompressedBlocksNotSupported,
    #[error("failed to evict cache: {0}")]
    EvictingCache(io::Error),
    #[error("file larger than max of {MAX_QCOW_FILE_SIZE}: {0}")]
    FileTooBig(u64),
    #[error("failed to get file size: {0}")]
    GettingFileSize(io::Error),
    #[error("failed to get refcount: {0}")]
    GettingRefcount(refcount::Error),
    #[error("failed to parse filename: {0}")]
    InvalidBackingFileName(str::Utf8Error),
    #[error("invalid cluster index")]
    InvalidClusterIndex,
    #[error("invalid cluster size")]
    InvalidClusterSize,
    #[error("invalid index")]
    InvalidIndex,
    #[error("invalid L1 table offset")]
    InvalidL1TableOffset,
    #[error("invalid L1 table size {0}")]
    InvalidL1TableSize(u32),
    #[error("invalid magic")]
    InvalidMagic,
    #[error("invalid offset")]
    InvalidOffset(u64),
    #[error("invalid refcount table offset")]
    InvalidRefcountTableOffset,
    #[error("invalid refcount table size: {0}")]
    InvalidRefcountTableSize(u64),
    #[error("no free clusters")]
    NoFreeClusters,
    #[error("no refcount clusters")]
    NoRefcountClusters,
    #[error("not enough space for refcounts")]
    NotEnoughSpaceForRefcounts,
    #[error("failed to open file: {0}")]
    OpeningFile(io::Error),
    #[error("failed to open file: {0}")]
    ReadingHeader(io::Error),
    #[error("failed to read pointers: {0}")]
    ReadingPointers(io::Error),
    #[error("failed to read ref count block: {0}")]
    ReadingRefCountBlock(refcount::Error),
    #[error("failed to read ref counts: {0}")]
    ReadingRefCounts(io::Error),
    #[error("failed to rebuild ref counts: {0}")]
    RebuildingRefCounts(io::Error),
    #[error("refcount table offset past file end")]
    RefcountTableOffEnd,
    #[error("too many clusters specified for refcount table")]
    RefcountTableTooLarge,
    #[error("failed to seek file: {0}")]
    SeekingFile(io::Error),
    #[error("failed to set refcount refcount: {0}")]
    SettingRefcountRefcount(io::Error),
    #[error("size too small for number of clusters")]
    SizeTooSmallForNumberOfClusters,
    #[error("the refcount table is too small to write beside internal snapshots")]
    SnapshotsNeedRefcounts,
    #[error(
        "internal snapshots are not supported for writable images whose refcounts need a repair"
    )]
    SnapshotsUnsupported,
    #[error("l1 entry table too large: {0}")]
    TooManyL1Entries(u64),
    #[error("ref count table too large: {0}")]
    TooManyRefcounts(u64),
    #[error(
        "compression type {compression_type} is inconsistent with the compression incompatible \
         feature bit (incompatible_features={incompatible_features:#x})"
    )]
    UnsupportedCompressionFeatureMismatch {
        compression_type: u8,
        incompatible_features: u64,
    },
    #[error("unsupported compression type: {0}")]
    UnsupportedCompressionType(u8),
    #[error("unsupported incompatible features: {0:#x}")]
    UnsupportedIncompatibleFeatures(u64),
    #[error("unsupported refcount order")]
    UnsupportedRefcountOrder,
    #[error("unsupported version: {0}")]
    UnsupportedVersion(u32),
    #[error("failed to write header: {0}")]
    WritingHeader(io::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

// Maximum data size supported.
const MAX_QCOW_FILE_SIZE: u64 = 0x01 << 44; // 16 TB.

// QCOW magic constant that starts the header.
pub const QCOW_MAGIC: u32 = 0x5146_49fb;
// Default to a cluster size of 2^DEFAULT_CLUSTER_BITS
const DEFAULT_CLUSTER_BITS: u32 = 16;
// Limit clusters to reasonable sizes. Choose the same limits as qemu. Making the clusters smaller
// increases the amount of overhead for book keeping.
const MIN_CLUSTER_BITS: u32 = 9;
const MAX_CLUSTER_BITS: u32 = 21;
// The L1 and RefCount table are kept in RAM, only handle files that require less than 35M entries.
// This easily covers 1 TB files. When support for bigger files is needed the assumptions made to
// keep these tables in RAM needs to be thrown out.
const MAX_RAM_POINTER_TABLE_SIZE: u64 = 35_000_000;
// Only support 2 byte refcounts, 2^refcount_order bits.
const DEFAULT_REFCOUNT_ORDER: u32 = 4;

const V3_BARE_HEADER_SIZE: u32 = 104;

// bits 0-8 and 56-63 are reserved.
const L1_TABLE_OFFSET_MASK: u64 = 0x00ff_ffff_ffff_fe00;
const L2_TABLE_OFFSET_MASK: u64 = 0x00ff_ffff_ffff_fe00;
// Flags
const COMPRESSED_FLAG: u64 = 1 << 62;
const CLUSTER_USED_FLAG: u64 = 1 << 63;
// QCOW_OFLAG_ZERO (qcow2 v3, standard cluster descriptor bit 0): the cluster reads as all zeroes,
// whatever the backing file holds there, without any host storage. In the L2 cache such a cluster
// is kept as exactly `ZERO_FLAG` (offset 0).
const ZERO_FLAG: u64 = 1 << 0;
// Only in memory, on plain L2 entries (where the bit is reserved, and zero) and on L1 entries about
// to be written: an internal snapshot references the cluster too, so it must be copied before it is
// written, and `OFLAG_COPIED` must not be set on it.
const SHARED_FLAG: u64 = 1 << 1;
const COMPATIBLE_FEATURES_LAZY_REFCOUNTS: u64 = 1 << 0;

// qcow2 "incompatible feature" bits (header offset 72). A bit set here that the implementation
// does not understand means the image cannot be parsed correctly, so opening must fail. The bits
// are, low to high: bit 0 dirty (refcounts may be stale; crosvm always rebuilds them, tolerated);
// bit 1 corrupt (rejected); bit 2 external data file (data lives in a separate file crosvm does
// not open, rejected); bit 3 compression type (a non-default/non-zlib compression type is in use;
// tolerated, but must be set iff the compression type header field is non-zero); bit 4 extended L2
// (128-bit L2 entries with a subcluster bitmap that crosvm's 64-bit L2 parsing cannot read,
// rejected).
const INCOMPATIBLE_FEATURES_DIRTY: u64 = 1 << 0;
const INCOMPATIBLE_FEATURES_COMPRESSION: u64 = 1 << 3;
// The set of incompatible feature bits crosvm can open. The dirty bit is tolerated because the
// refcounts are always rebuilt; the compression bit is tolerated because compressed clusters are
// decompressed on read. Any bit outside this mask (corrupt, external data file, extended L2, or a
// bit from a future format revision) makes the image unparseable and is rejected.
const SUPPORTED_INCOMPATIBLE_FEATURES: u64 =
    INCOMPATIBLE_FEATURES_DIRTY | INCOMPATIBLE_FEATURES_COMPRESSION;

// Compressed clusters are stored in 512 byte sectors.
const QCOW_COMPRESSED_SECTOR_SIZE: u64 = 512;
// Compression algorithm used by compressed clusters (value of the compression type
// header extension). 0 = zlib (raw DEFLATE), 1 = zstd.
const QCOW_COMPRESSION_TYPE_ZLIB: u8 = 0;
const QCOW_COMPRESSION_TYPE_ZSTD: u8 = 1;

// Upper bound on the memory used by the decompressed-cluster LRU cache. At least one cluster is
// always cached; with the qcow2 default 64 KiB cluster size this holds 32 clusters.
const DECOMPRESSED_CLUSTER_CACHE_BYTES: u64 = 2 << 20;

// Upper bound on the memory used by the in-memory L2 table cache (64 MiB -> 1024 entries at
// default 64 KiB clusters covering 512 GiB virtual space, or 32 entries at 2 MiB clusters).
const L2_CACHE_MAX_BYTES: u64 = 64 << 20;
const L2_CACHE_MIN_ENTRIES: usize = 16;
const L2_CACHE_MAX_ENTRIES: usize = 1024;

// Upper bound on the number of worker threads used to decompress the clusters of a single read
// request in parallel. Decompression is pure CPU work, so parallelizing it across cores turns the
// per-cluster decode of a large (multi-cluster) compressed read from serial into concurrent. The
// cap keeps a burst of large reads from oversubscribing the host; single-cluster reads never spawn
// a thread (they decode inline).
const MAX_DECODE_THREADS: usize = 8;

// The format supports a "header extension area", that crosvm does not use.
const QCOW_EMPTY_HEADER_EXTENSION_SIZE: u32 = 8;

// Defined by the specification
const MAX_BACKING_FILE_SIZE: u32 = 1023;

/// Contains the information from the header of a qcow file.
#[derive(Clone, Debug)]
pub struct QcowHeader {
    pub magic: u32,
    pub version: u32,

    pub backing_file_offset: u64,
    pub backing_file_size: u32,

    pub cluster_bits: u32,
    pub size: u64,
    pub crypt_method: u32,

    pub l1_size: u32,
    pub l1_table_offset: u64,

    pub refcount_table_offset: u64,
    pub refcount_table_clusters: u32,

    pub nb_snapshots: u32,
    pub snapshots_offset: u64,

    // v3 entries
    pub incompatible_features: u64,
    pub compatible_features: u64,
    pub autoclear_features: u64,
    pub refcount_order: u32,
    pub header_size: u32,

    // Compression algorithm for compressed clusters, from the compression type header
    // extension. Defaults to zlib (0) when the extension is absent.
    pub compression_type: u8,

    // Post-header entries
    pub backing_file_path: Option<String>,
}

// Reads the next u8 from the file.
fn read_u8_from_file(mut f: &File) -> Result<u8> {
    let mut value = [0u8; 1];
    (&mut f)
        .read_exact(&mut value)
        .map_err(Error::ReadingHeader)?;
    Ok(value[0])
}

// Reads the next u16 from the file.
fn read_u16_from_file(mut f: &File) -> Result<u16> {
    let mut value = [0u8; 2];
    (&mut f)
        .read_exact(&mut value)
        .map_err(Error::ReadingHeader)?;
    Ok(u16::from_be_bytes(value))
}

// Reads the next u32 from the file.
fn read_u32_from_file(mut f: &File) -> Result<u32> {
    let mut value = [0u8; 4];
    (&mut f)
        .read_exact(&mut value)
        .map_err(Error::ReadingHeader)?;
    Ok(u32::from_be_bytes(value))
}

// Reads the next u64 from the file.
fn read_u64_from_file(mut f: &File) -> Result<u64> {
    let mut value = [0u8; 8];
    (&mut f)
        .read_exact(&mut value)
        .map_err(Error::ReadingHeader)?;
    Ok(u64::from_be_bytes(value))
}

// Reads from `r` until `buf` is completely filled or the reader reaches its end, and zeroes the
// rest: a decoder may use the buffer behind what it returns (libzstd copies in whole words). qcow2
// compressed clusters always decompress to a full cluster, but tolerating a short read keeps this
// robust against images whose final cluster is not padded.
fn read_fill(r: &mut impl Read, buf: &mut [u8]) -> std::io::Result<()> {
    let mut filled = 0;
    while filled < buf.len() {
        match r.read(&mut buf[filled..]) {
            Ok(0) => break,
            Ok(n) => filled += n,
            Err(ref e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    buf[filled..].fill(0);
    Ok(())
}

// Decompresses one zstd-compressed qcow2 cluster (via C libzstd) into `out` and zeroes the rest,
// as qemu does.
// single_frame() stops at the frame boundary, so the sector-granular padding stored after the
// compressed frame is never parsed and a short frame simply hits EOF, matching qemu.
fn decompress_zstd_cluster(compressed: &[u8], out: &mut [u8]) -> std::io::Result<()> {
    let decoder = zstd::stream::read::Decoder::with_buffer(compressed)?;
    read_fill(&mut decoder.single_frame(), out)
}

// Decompresses one compressed qcow2 cluster of the given `compression_type` into `out`, zeroing
// what a short frame does not fill, as qemu does. This is the pure-CPU core
// of decode with no `&self` dependency, so it can run on a worker thread.
fn decompress_cluster_into(
    compression_type: u8,
    compressed: &[u8],
    out: &mut [u8],
) -> std::io::Result<()> {
    match compression_type {
        QCOW_COMPRESSION_TYPE_ZSTD => decompress_zstd_cluster(compressed, out),
        _ => {
            // zlib compression in qcow2 is a raw DEFLATE stream with no zlib header.
            let mut decoder = flate2::read::DeflateDecoder::new(compressed);
            read_fill(&mut decoder, out)
        }
    }
}

// Decompresses a batch of compressed clusters, one `(l2_entry, compressed_bytes)` job each, into
// full `cluster_size` buffers. Decode is pure CPU work, so for two or more jobs the batch is split
// across up to `MAX_DECODE_THREADS` scoped worker threads and decoded concurrently; a single job
// (or zero) decodes inline to avoid thread-spawn overhead. The returned order is unspecified.
fn decompress_clusters_parallel(
    compression_type: u8,
    cluster_size: usize,
    jobs: Vec<(u64, Vec<u8>)>,
) -> std::io::Result<Vec<(u64, Vec<u8>)>> {
    // Decodes one chunk of jobs sequentially.
    let decode_chunk = |chunk: &[(u64, Vec<u8>)]| -> std::io::Result<Vec<(u64, Vec<u8>)>> {
        chunk
            .iter()
            .map(|(l2_entry, compressed)| {
                let mut out = vec![0u8; cluster_size];
                decompress_cluster_into(compression_type, compressed, &mut out)?;
                Ok((*l2_entry, out))
            })
            .collect()
    };

    if jobs.len() < 2 {
        return decode_chunk(&jobs);
    }

    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .clamp(1, MAX_DECODE_THREADS)
        .min(jobs.len());
    let chunk_size = jobs.len().div_ceil(threads);

    std::thread::scope(|scope| {
        let handles: Vec<_> = jobs
            .chunks(chunk_size)
            .map(|chunk| scope.spawn(|| decode_chunk(chunk)))
            .collect();

        let mut decoded = Vec::with_capacity(jobs.len());
        for handle in handles {
            let chunk = handle
                .join()
                .map_err(|_| io::Error::other("qcow: decompression worker panicked"))??;
            decoded.extend(chunk);
        }
        Ok(decoded)
    })
}

impl QcowHeader {
    /// Creates a QcowHeader from a reference to a file.
    pub fn new(f: &mut File) -> Result<QcowHeader> {
        f.seek(SeekFrom::Start(0)).map_err(Error::ReadingHeader)?;

        let magic = read_u32_from_file(f)?;
        if magic != QCOW_MAGIC {
            return Err(Error::InvalidMagic);
        }

        let mut header = QcowHeader {
            magic,
            version: read_u32_from_file(f)?,
            backing_file_offset: read_u64_from_file(f)?,
            backing_file_size: read_u32_from_file(f)?,
            cluster_bits: read_u32_from_file(f)?,
            size: read_u64_from_file(f)?,
            crypt_method: read_u32_from_file(f)?,
            l1_size: read_u32_from_file(f)?,
            l1_table_offset: read_u64_from_file(f)?,
            refcount_table_offset: read_u64_from_file(f)?,
            refcount_table_clusters: read_u32_from_file(f)?,
            nb_snapshots: read_u32_from_file(f)?,
            snapshots_offset: read_u64_from_file(f)?,
            incompatible_features: read_u64_from_file(f)?,
            compatible_features: read_u64_from_file(f)?,
            autoclear_features: read_u64_from_file(f)?,
            refcount_order: read_u32_from_file(f)?,
            header_size: read_u32_from_file(f)?,
            compression_type: QCOW_COMPRESSION_TYPE_ZLIB,
            backing_file_path: None,
        };
        if header.backing_file_size > MAX_BACKING_FILE_SIZE {
            return Err(Error::BackingFileTooLong(header.backing_file_size as usize));
        }
        // The compression type is an additional header field at offset 104 (one byte, followed by
        // seven bytes of padding), present when the header is extended past the bare v3 layout.
        // qemu writes it and sets incompatible feature bit 3 whenever the type is not zlib.
        if header.version >= 3 && header.header_size > V3_BARE_HEADER_SIZE {
            f.seek(SeekFrom::Start(u64::from(V3_BARE_HEADER_SIZE)))
                .map_err(Error::ReadingHeader)?;
            header.compression_type = read_u8_from_file(f)?;
        }
        if header.backing_file_offset != 0 {
            f.seek(SeekFrom::Start(header.backing_file_offset))
                .map_err(Error::ReadingHeader)?;
            let mut backing_file_name_bytes = vec![0u8; header.backing_file_size as usize];
            f.read_exact(&mut backing_file_name_bytes)
                .map_err(Error::ReadingHeader)?;
            header.backing_file_path = Some(
                String::from_utf8(backing_file_name_bytes)
                    .map_err(|err| Error::InvalidBackingFileName(err.utf8_error()))?,
            );
        }
        Ok(header)
    }

    pub fn create_for_size_and_path(size: u64, backing_file: Option<&str>) -> Result<QcowHeader> {
        let cluster_bits: u32 = DEFAULT_CLUSTER_BITS;
        let cluster_size: u32 = 0x01 << cluster_bits;
        let max_length: usize =
            (cluster_size - V3_BARE_HEADER_SIZE - QCOW_EMPTY_HEADER_EXTENSION_SIZE) as usize;
        if let Some(path) = backing_file {
            if path.len() > max_length {
                return Err(Error::BackingFileTooLong(path.len() - max_length));
            }
        }
        // L2 blocks are always one cluster long. They contain cluster_size/sizeof(u64) addresses.
        let l2_size: u32 = cluster_size / size_of::<u64>() as u32;
        let num_clusters: u32 = size.div_ceil(u64::from(cluster_size)) as u32;
        let num_l2_clusters: u32 = num_clusters.div_ceil(l2_size);
        let l1_clusters: u32 = num_l2_clusters.div_ceil(cluster_size);
        let header_clusters = (size_of::<QcowHeader>() as u32).div_ceil(cluster_size);
        Ok(QcowHeader {
            magic: QCOW_MAGIC,
            version: 3,
            backing_file_offset: (if backing_file.is_none() {
                0
            } else {
                V3_BARE_HEADER_SIZE + QCOW_EMPTY_HEADER_EXTENSION_SIZE
            }) as u64,
            backing_file_size: backing_file.map_or(0, |x| x.len()) as u32,
            cluster_bits: DEFAULT_CLUSTER_BITS,
            size,
            crypt_method: 0,
            l1_size: num_l2_clusters,
            l1_table_offset: u64::from(cluster_size),
            // The refcount table is after l1 + header.
            refcount_table_offset: u64::from(cluster_size * (l1_clusters + 1)),
            refcount_table_clusters: {
                // Pre-allocate enough clusters for the entire refcount table as it must be
                // continuous in the file. Allocate enough space to refcount all clusters, including
                // the refcount clusters.
                let max_refcount_clusters = max_refcount_clusters(
                    DEFAULT_REFCOUNT_ORDER,
                    cluster_size,
                    num_clusters + l1_clusters + num_l2_clusters + header_clusters,
                ) as u32;
                // The refcount table needs to store the offset of each refcount cluster.
                (max_refcount_clusters * size_of::<u64>() as u32).div_ceil(cluster_size)
            },
            nb_snapshots: 0,
            snapshots_offset: 0,
            incompatible_features: 0,
            compatible_features: 0,
            autoclear_features: 0,
            refcount_order: DEFAULT_REFCOUNT_ORDER,
            header_size: V3_BARE_HEADER_SIZE,
            compression_type: QCOW_COMPRESSION_TYPE_ZLIB,
            backing_file_path: backing_file.map(String::from),
        })
    }

    /// Write the header to `file`.
    pub fn write_to<F: Write + Seek>(&self, file: &mut F) -> Result<()> {
        // Writes the next u32 to the file.
        fn write_u32_to_file<F: Write>(f: &mut F, value: u32) -> Result<()> {
            f.write_all(&value.to_be_bytes())
                .map_err(Error::WritingHeader)
        }

        // Writes the next u64 to the file.
        fn write_u64_to_file<F: Write>(f: &mut F, value: u64) -> Result<()> {
            f.write_all(&value.to_be_bytes())
                .map_err(Error::WritingHeader)
        }

        write_u32_to_file(file, self.magic)?;
        write_u32_to_file(file, self.version)?;
        write_u64_to_file(file, self.backing_file_offset)?;
        write_u32_to_file(file, self.backing_file_size)?;
        write_u32_to_file(file, self.cluster_bits)?;
        write_u64_to_file(file, self.size)?;
        write_u32_to_file(file, self.crypt_method)?;
        write_u32_to_file(file, self.l1_size)?;
        write_u64_to_file(file, self.l1_table_offset)?;
        write_u64_to_file(file, self.refcount_table_offset)?;
        write_u32_to_file(file, self.refcount_table_clusters)?;
        write_u32_to_file(file, self.nb_snapshots)?;
        write_u64_to_file(file, self.snapshots_offset)?;
        write_u64_to_file(file, self.incompatible_features)?;
        write_u64_to_file(file, self.compatible_features)?;
        write_u64_to_file(file, self.autoclear_features)?;
        write_u32_to_file(file, self.refcount_order)?;
        write_u32_to_file(file, self.header_size)?;
        write_u32_to_file(file, 0)?; // header extension type: end of header extension area
        write_u32_to_file(file, 0)?; // length of header extension data: 0
        if let Some(backing_file_path) = self.backing_file_path.as_ref() {
            write!(file, "{}", backing_file_path).map_err(Error::WritingHeader)?;
        }

        // Set the file length by seeking and writing a zero to the last byte. This avoids needing
        // a `File` instead of anything that implements seek as the `file` argument.
        // Zeros out the l1 and refcount table clusters.
        let cluster_size = 0x01u64 << self.cluster_bits;
        let refcount_blocks_size = u64::from(self.refcount_table_clusters) * cluster_size;
        file.seek(SeekFrom::Start(
            self.refcount_table_offset + refcount_blocks_size - 2,
        ))
        .map_err(Error::WritingHeader)?;
        file.write(&[0u8]).map_err(Error::WritingHeader)?;

        Ok(())
    }
}

fn max_refcount_clusters(refcount_order: u32, cluster_size: u32, num_clusters: u32) -> u64 {
    // Use u64 as the product of the u32 inputs can overflow.
    let refcount_bytes = (0x01 << refcount_order as u64) / 8;
    let for_data = (u64::from(num_clusters) * refcount_bytes).div_ceil(u64::from(cluster_size));
    let for_refcounts = (for_data * refcount_bytes).div_ceil(u64::from(cluster_size));
    for_data + for_refcounts
}

// Decodes a compressed cluster L2 entry (bit 62 set) into the host byte offset and byte length
// of its compressed payload, per the qcow2 specification. The low `csize_shift` bits hold the
// host byte offset; the next `cluster_bits - 8` bits hold the number of 512 byte sectors minus one.
fn decode_compressed_descriptor(l2_entry: u64, cluster_bits: u64) -> (u64, u64) {
    let csize_shift = 62 - (cluster_bits - 8);
    let offset_mask = (1u64 << csize_shift) - 1;
    let sectors_mask = (1u64 << (cluster_bits - 8)) - 1;
    let coffset = l2_entry & offset_mask;
    let nb_csectors = ((l2_entry >> csize_shift) & sectors_mask) + 1;
    let csize =
        nb_csectors * QCOW_COMPRESSED_SECTOR_SIZE - (coffset & (QCOW_COMPRESSED_SECTOR_SIZE - 1));
    (coffset, csize)
}

// Returns the cluster-aligned host cluster addresses spanned by the compressed payload referenced
// by `l2_entry`. A single compressed cluster's byte-packed payload may straddle two host clusters,
// and several compressed clusters may share one host cluster, so refcounts are kept per host
// cluster (this is what makes shared compressed storage safe to reference-count and reclaim).
fn compressed_host_clusters(l2_entry: u64, cluster_bits: u64) -> Vec<u64> {
    let cluster_size = 1u64 << cluster_bits;
    let (coffset, csize) = decode_compressed_descriptor(l2_entry, cluster_bits);
    if csize == 0 {
        return Vec::new();
    }
    let first = (coffset / cluster_size) * cluster_size;
    let last = ((coffset + csize - 1) / cluster_size) * cluster_size;
    let mut clusters = Vec::new();
    let mut addr = first;
    while addr <= last {
        clusters.push(addr);
        addr += cluster_size;
    }
    clusters
}

/// Represents a qcow2 file. This is a sparse file format maintained by the qemu project.
/// Full documentation of the format can be found in the qemu repository.
///
/// # Example
///
/// ```
/// # use std::path::PathBuf;
/// # use base::FileReadWriteAtVolatile;
/// # use disk::QcowFile;
/// # use disk::DiskFileParams;
/// # use base::VolatileSlice;
/// # fn test(file: std::fs::File, path: PathBuf) -> std::io::Result<()> {
///     let mut q = QcowFile::from(file, DiskFileParams {
///         path,
///         is_read_only: false,
///         is_sparse_file: false,
///         is_overlapped: false,
///         is_direct: false,
///         lock: true,
///         depth: 0,
///     }).expect("Can't open qcow file");
///     let mut buf = [0u8; 12];
///     let mut vslice = VolatileSlice::new(&mut buf);
///     q.read_at_volatile(vslice, 10)?;
/// #   Ok(())
/// # }
/// ```
#[derive(Debug)]
pub struct QcowFile {
    inner: Mutex<QcowFileInner>,
    // Duplicate fd for lock-free concurrent `pread` across BlockingPool worker threads.
    io_file: File,
    // Shared lock across concurrent reads; exclusive lock across writes, hole punches, and syncs.
    // Always acquired before `inner` to guarantee a single deadlock-free lock order.
    io_lock: std::sync::RwLock<()>,
    // Copy of `inner.header.size` outside the mutex.
    virtual_size: u64,
}

enum ReadExtent {
    Disk {
        slice_off: usize,
        host_off: u64,
        len: usize,
    },
    Zero {
        slice_off: usize,
        len: usize,
    },
}

#[derive(Debug)]
// How the data for a guest cluster is stored in the qcow file.
enum ClusterData {
    // The cluster is not allocated; reads return zeroes (or the backing file's contents).
    Unallocated,
    // The cluster is stored uncompressed at this absolute offset in the raw file.
    Plain(u64),
    // The cluster is stored compressed. The value is the raw (unmasked) L2 entry, which encodes
    // the host offset and size of the compressed data.
    Compressed(u64),
    // The cluster is a qcow2 "zero cluster": it reads as zeroes even when a backing file is in
    // use, and occupies no host storage.
    Zero,
}

// The source of data for a single cluster-bounded read.
enum ReadSource<'a> {
    // Read the bytes from this disk file at the given offset.
    Disk {
        file: &'a mut dyn DiskFile,
        offset: u64,
    },
    // Copy the bytes directly from this in-memory buffer (a decompressed cluster).
    Memory(&'a [u8]),
    // The range reads back as zeroes.
    Zero,
}

#[derive(Debug)]
struct QcowFileInner {
    raw_file: QcowRawFile,
    header: QcowHeader,
    // Whether clusters may be shared with internal snapshots. Never for images opened read-only.
    has_snapshots: bool,
    l1_table: VecCache<u64>,
    l2_entries: u64,
    l2_cache: CacheMap<VecCache<u64>>,
    refcounts: RefCount,
    current_offset: u64,
    unref_clusters: Vec<u64>, // List of freshly unreferenced clusters.
    // List of unreferenced clusters available to be used. unref clusters become available once the
    // removal of references to them have been synced to disk.
    avail_clusters: Vec<u64>,
    // Host clusters backing freed compressed data, hole-punched only after the metadata that
    // stopped referencing them is durable (end of sync_caches). Punching immediately would zero
    // data the on-disk tables still point at, corrupting the image if crosvm crashed before the
    // next flush.
    punch_clusters: Vec<u64>,
    backing_file: Option<Box<dyn DiskFile>>,
    // LRU cache of recently decompressed clusters, keyed by raw L2 entry, most recently used at
    // the front. Avoids re-decompressing when a guest issues several sub-cluster reads to the
    // same cluster or revisits a hot cluster. Bounded by DECOMPRESSED_CLUSTER_CACHE_BYTES.
    decompressed_clusters: VecDeque<(u64, Vec<u8>)>,
    // Tracks whether any data cluster or metadata has been dirtied since the last sync_caches().
    dirty_data: bool,
    // Tracks whether the underlying host file grew (requires sync_all instead of sync_data).
    file_grew: bool,
}

impl DiskFile for QcowFile {}

impl DiskFlush for QcowFile {
    fn flush(&self) -> io::Result<()> {
        // Using fsync is overkill here, but, the code for flushing state to file tangled up with
        // the fsync, so it is best we can do for now.
        self.fsync()
    }
}

impl QcowFile {
    /// Creates a QcowFile from `file`. File must be a valid qcow2 image.
    pub fn from(mut file: File, params: DiskFileParams) -> Result<QcowFile> {
        let header = QcowHeader::new(&mut file)?;

        // Only v3 files are supported.
        if header.version != 3 {
            return Err(Error::UnsupportedVersion(header.version));
        }

        // Reject images that set an incompatible feature crosvm cannot honor (external data file,
        // extended L2 entries, the corrupt bit, or any unknown future bit). Parsing such an image
        // as if the feature were absent would silently return wrong data, so refuse to open it.
        let unsupported = header.incompatible_features & !SUPPORTED_INCOMPATIBLE_FEATURES;
        if unsupported != 0 {
            return Err(Error::UnsupportedIncompatibleFeatures(unsupported));
        }

        // Compressed clusters are decompressed on read; only zlib and zstd are understood.
        if header.compression_type != QCOW_COMPRESSION_TYPE_ZLIB
            && header.compression_type != QCOW_COMPRESSION_TYPE_ZSTD
        {
            return Err(Error::UnsupportedCompressionType(header.compression_type));
        }

        // The compression incompatible feature bit must be set exactly when a non-default
        // (non-zlib) compression type is used. A mismatch means the header is malformed:
        // e.g. a zstd image without the bit would be mis-detected as zlib by other tools,
        // and the bit without a matching type is meaningless. Refuse either way instead of
        // guessing.
        let compression_bit_set =
            header.incompatible_features & INCOMPATIBLE_FEATURES_COMPRESSION != 0;
        let non_default_compression = header.compression_type != QCOW_COMPRESSION_TYPE_ZLIB;
        if compression_bit_set != non_default_compression {
            return Err(Error::UnsupportedCompressionFeatureMismatch {
                compression_type: header.compression_type,
                incompatible_features: header.incompatible_features,
            });
        }

        // Make sure that the L1 table fits in RAM.
        if u64::from(header.l1_size) > MAX_RAM_POINTER_TABLE_SIZE {
            return Err(Error::InvalidL1TableSize(header.l1_size));
        }

        let cluster_bits: u32 = header.cluster_bits;
        if !(MIN_CLUSTER_BITS..=MAX_CLUSTER_BITS).contains(&cluster_bits) {
            return Err(Error::InvalidClusterSize);
        }
        let cluster_size = 0x01u64 << cluster_bits;

        // Limit the total size of the disk.
        if header.size > MAX_QCOW_FILE_SIZE {
            return Err(Error::FileTooBig(header.size));
        }

        let backing_file = if let Some(backing_file_path) = header.backing_file_path.as_ref() {
            let backing_file = open_disk_file(DiskFileParams {
                path: PathBuf::from(backing_file_path),
                // The backing file is only read from.
                is_read_only: true,
                // Sparse isn't meaningful for read only files.
                is_sparse_file: false,
                // TODO: Should pass `params.is_overlapped` through here. Needs testing.
                is_overlapped: false,
                is_direct: params.is_direct,
                lock: params.lock,
                depth: params.depth + 1,
            })
            .map_err(|e| Error::BackingFileOpen(Box::new(e)))?;
            Some(backing_file)
        } else {
            None
        };

        // Only support two byte refcounts.
        let refcount_bits: u64 = 0x01u64
            .checked_shl(header.refcount_order)
            .ok_or(Error::UnsupportedRefcountOrder)?;
        if refcount_bits != 16 {
            return Err(Error::UnsupportedRefcountOrder);
        }
        let refcount_bytes = (refcount_bits + 7) / 8;

        // Need at least one refcount cluster
        if header.refcount_table_clusters == 0 {
            return Err(Error::NoRefcountClusters);
        }
        offset_is_cluster_boundary(header.l1_table_offset, header.cluster_bits)?;
        offset_is_cluster_boundary(header.snapshots_offset, header.cluster_bits)?;

        // Writes copy whatever an internal snapshot still shares, which its refcount tells
        // (`SHARED_FLAG`). Snapshots cannot be made, applied or deleted here.
        let has_snapshots = !params.is_read_only && header.nb_snapshots != 0;
        // refcount table must be a cluster boundary, and within the file's virtual or actual size.
        offset_is_cluster_boundary(header.refcount_table_offset, header.cluster_bits)?;
        let file_size = file.metadata().map_err(Error::GettingFileSize)?.len();
        if header.refcount_table_offset > max(file_size, header.size) {
            return Err(Error::RefcountTableOffEnd);
        }

        // The first cluster should always have a non-zero refcount, so if it is 0,
        // this is an old file with broken refcounts, which requires a rebuild.
        let mut refcount_rebuild_required = true;
        file.seek(SeekFrom::Start(header.refcount_table_offset))
            .map_err(Error::SeekingFile)?;
        let first_refblock_addr = read_u64_from_file(&file)?;
        if first_refblock_addr != 0 {
            file.seek(SeekFrom::Start(first_refblock_addr))
                .map_err(Error::SeekingFile)?;
            let first_cluster_refcount = read_u16_from_file(&file)?;
            if first_cluster_refcount != 0 {
                refcount_rebuild_required = false;
            }
        }

        if (header.compatible_features & COMPATIBLE_FEATURES_LAZY_REFCOUNTS) != 0 {
            refcount_rebuild_required = true;
        }

        // The dirty bit means the refcounts were left in an unknown state by an interrupted write.
        // We tolerate opening such an image (unlike the other incompatible bits), but only after
        // rebuilding the refcounts from the L1/L2 tables; trusting stale refcounts could hand out a
        // cluster that is still in use and corrupt the image.
        if (header.incompatible_features & INCOMPATIBLE_FEATURES_DIRTY) != 0 {
            refcount_rebuild_required = true;
        }

        let mut raw_file =
            QcowRawFile::from(file, cluster_size).ok_or(Error::InvalidClusterSize)?;
        // A rebuild only walks the active L1 table: clusters that only a snapshot references would be
        // counted as free and handed out again. `qemu-img check -r all` can repair such an image.
        if refcount_rebuild_required && has_snapshots {
            return Err(Error::SnapshotsUnsupported);
        }
        if refcount_rebuild_required {
            QcowFileInner::rebuild_refcounts(&mut raw_file, header.clone())?;
        }

        let l2_size = cluster_size / size_of::<u64>() as u64;
        let num_clusters = header.size.div_ceil(cluster_size);
        let num_l2_clusters = num_clusters.div_ceil(l2_size);
        let l1_clusters = num_l2_clusters.div_ceil(cluster_size);
        let header_clusters = (size_of::<QcowHeader>() as u64).div_ceil(cluster_size);
        if num_l2_clusters > MAX_RAM_POINTER_TABLE_SIZE {
            return Err(Error::TooManyL1Entries(num_l2_clusters));
        }
        let l1_table = VecCache::from_vec(
            raw_file
                .read_pointer_table(
                    header.l1_table_offset,
                    num_l2_clusters,
                    Some(L1_TABLE_OFFSET_MASK),
                )
                .map_err(Error::ReadingHeader)?,
        );

        let num_clusters = header.size.div_ceil(cluster_size);
        let refcount_clusters = max_refcount_clusters(
            header.refcount_order,
            cluster_size as u32,
            (num_clusters + l1_clusters + num_l2_clusters + header_clusters) as u32,
        );
        // Check that the given header doesn't have a suspiciously sized refcount table.
        if !has_snapshots && u64::from(header.refcount_table_clusters) > 2 * refcount_clusters {
            return Err(Error::RefcountTableTooLarge);
        }
        if l1_clusters + refcount_clusters > MAX_RAM_POINTER_TABLE_SIZE {
            return Err(Error::TooManyRefcounts(refcount_clusters));
        }
        let refcount_block_entries = cluster_size / refcount_bytes;
        let refcount_table_entries = if has_snapshots {
            // The file holds more than the disk is large, so the whole table counts.
            u64::from(header.refcount_table_clusters) * (cluster_size / size_of::<u64>() as u64)
        } else {
            refcount_clusters
        };
        // The table cannot grow here. Every cluster of the disk may be copied once, on top of what
        // the file holds; an image that has no counts for that would run full halfway. A table of
        // one cluster is enough for 16 TiB with clusters of 64 KiB.
        if has_snapshots {
            let clusters = file_size.div_ceil(cluster_size) + num_clusters + num_l2_clusters;
            let needed = clusters + clusters / refcount_block_entries * 2 + 64;
            if needed > refcount_table_entries * refcount_block_entries {
                return Err(Error::SnapshotsNeedRefcounts);
            }
        }
        let refcounts = RefCount::new(
            &mut raw_file,
            header.refcount_table_offset,
            refcount_table_entries,
            refcount_block_entries,
            cluster_size,
        )
        .map_err(Error::ReadingRefCounts)?;

        let l2_entries = cluster_size / size_of::<u64>() as u64;
        let l2_cache_max = (L2_CACHE_MAX_BYTES / cluster_size)
            .clamp(L2_CACHE_MIN_ENTRIES as u64, L2_CACHE_MAX_ENTRIES as u64)
            as usize;

        let mut inner = QcowFileInner {
            raw_file,
            header,
            has_snapshots,
            l1_table,
            l2_entries,
            l2_cache: CacheMap::new(l2_cache_max),
            refcounts,
            current_offset: 0,
            unref_clusters: Vec::new(),
            avail_clusters: Vec::new(),
            punch_clusters: Vec::new(),
            backing_file,
            decompressed_clusters: VecDeque::new(),
            dirty_data: refcount_rebuild_required,
            file_grew: refcount_rebuild_required,
        };

        // Check that the L1 and refcount tables fit in a 64bit address space.
        inner
            .header
            .l1_table_offset
            .checked_add(inner.l1_address_offset(inner.virtual_size()))
            .ok_or(Error::InvalidL1TableOffset)?;
        inner
            .header
            .refcount_table_offset
            .checked_add(u64::from(inner.header.refcount_table_clusters) * cluster_size)
            .ok_or(Error::InvalidRefcountTableOffset)?;

        inner.find_avail_clusters()?;

        let virtual_size = inner.virtual_size();
        let io_file = inner
            .raw_file
            .file()
            .try_clone()
            .map_err(Error::OpeningFile)?;
        Ok(QcowFile {
            inner: Mutex::new(inner),
            io_file,
            io_lock: std::sync::RwLock::new(()),
            virtual_size,
        })
    }

    /// Creates a new QcowFile at the given path.
    pub fn new(file: File, params: DiskFileParams, virtual_size: u64) -> Result<QcowFile> {
        let header = QcowHeader::create_for_size_and_path(virtual_size, None)?;
        QcowFile::new_from_header(file, params, header)
    }

    /// Creates a new QcowFile at the given path.
    pub fn new_from_backing(
        file: File,
        params: DiskFileParams,
        backing_file_name: &str,
    ) -> Result<QcowFile> {
        // Open the backing file as a `DiskFile` to determine its size (which may not match the
        // filesystem size).
        let size = {
            let backing_file = open_disk_file(DiskFileParams {
                path: PathBuf::from(backing_file_name),
                // The backing file is only read from.
                is_read_only: true,
                // Sparse isn't meaningful for read only files.
                is_sparse_file: false,
                // TODO: Should pass `params.is_overlapped` through here. Needs testing.
                is_overlapped: false,
                is_direct: params.is_direct,
                lock: params.lock,
                depth: params.depth + 1,
            })
            .map_err(|e| Error::BackingFileOpen(Box::new(e)))?;
            backing_file.get_len().map_err(Error::BackingFileIo)?
        };
        let header = QcowHeader::create_for_size_and_path(size, Some(backing_file_name))?;
        QcowFile::new_from_header(file, params, header)
    }

    fn new_from_header(
        mut file: File,
        params: DiskFileParams,
        header: QcowHeader,
    ) -> Result<QcowFile> {
        file.seek(SeekFrom::Start(0)).map_err(Error::SeekingFile)?;
        header.write_to(&mut file)?;

        let mut qcow = Self::from(file, params)?;
        let inner = qcow.inner.get_mut();
        // header.write_to() wrote the initial header and extended the file size.
        inner.dirty_data = true;
        inner.file_grew = true;

        // Set the refcount for each refcount table cluster.
        let cluster_size = 0x01u64 << inner.header.cluster_bits;
        let refcount_table_base = inner.header.refcount_table_offset;
        let end_cluster_addr =
            refcount_table_base + u64::from(inner.header.refcount_table_clusters) * cluster_size;

        let mut cluster_addr = 0;
        while cluster_addr < end_cluster_addr {
            let mut unref_clusters = inner
                .set_cluster_refcount(cluster_addr, 1)
                .map_err(Error::SettingRefcountRefcount)?;
            inner.unref_clusters.append(&mut unref_clusters);
            cluster_addr += cluster_size;
        }

        Ok(qcow)
    }

    pub fn set_backing_file(&mut self, backing: Option<Box<dyn DiskFile>>) {
        self.inner.get_mut().backing_file = backing;
    }
}

impl QcowFileInner {
    /// Returns every cluster in the file with a 0 refcount. Used for testing.
    #[cfg(test)]
    fn zero_refcount_clusters(&mut self) -> Result<Vec<u64>> {
        let file_size = self
            .raw_file
            .file_mut()
            .metadata()
            .map_err(Error::GettingFileSize)?
            .len();
        let cluster_size = 0x01u64 << self.header.cluster_bits;

        let mut zeros = Vec::new();
        let mut cluster_addr = 0;
        while cluster_addr < file_size {
            let cluster_refcount = self
                .refcounts
                .get_cluster_refcount(&mut self.raw_file, cluster_addr)
                .map_err(Error::GettingRefcount)?;
            if cluster_refcount == 0 {
                zeros.push(cluster_addr);
            }
            cluster_addr += cluster_size;
        }
        Ok(zeros)
    }

    fn find_avail_clusters(&mut self) -> Result<()> {
        let cluster_size = self.raw_file.cluster_size();

        let file_size = self
            .raw_file
            .file_mut()
            .metadata()
            .map_err(Error::GettingFileSize)?
            .len();

        for i in (0..file_size).step_by(cluster_size as usize) {
            let refcount = self
                .refcounts
                .get_cluster_refcount(&mut self.raw_file, i)
                .map_err(Error::GettingRefcount)?;
            if refcount == 0 {
                self.avail_clusters.push(i);
            }
        }

        Ok(())
    }

    /// Rebuild the reference count tables.
    fn rebuild_refcounts(raw_file: &mut QcowRawFile, header: QcowHeader) -> Result<()> {
        fn add_ref(refcounts: &mut [u16], cluster_size: u64, cluster_address: u64) -> Result<()> {
            let idx = (cluster_address / cluster_size) as usize;
            if idx >= refcounts.len() {
                return Err(Error::InvalidClusterIndex);
            }
            refcounts[idx] += 1;
            Ok(())
        }

        // Add a reference to the first cluster (header plus extensions).
        fn set_header_refcount(refcounts: &mut [u16], cluster_size: u64) -> Result<()> {
            add_ref(refcounts, cluster_size, 0)
        }

        // Add references to the L1 table clusters.
        fn set_l1_refcounts(
            refcounts: &mut [u16],
            header: QcowHeader,
            cluster_size: u64,
        ) -> Result<()> {
            let l1_clusters = u64::from(header.l1_size).div_ceil(cluster_size);
            let l1_table_offset = header.l1_table_offset;
            for i in 0..l1_clusters {
                add_ref(refcounts, cluster_size, l1_table_offset + i * cluster_size)?;
            }
            Ok(())
        }

        // Traverse the L1 and L2 tables to find all reachable data clusters.
        fn set_data_refcounts(
            refcounts: &mut [u16],
            header: QcowHeader,
            cluster_size: u64,
            raw_file: &mut QcowRawFile,
        ) -> Result<()> {
            let l1_table = raw_file
                .read_pointer_table(
                    header.l1_table_offset,
                    header.l1_size as u64,
                    Some(L1_TABLE_OFFSET_MASK),
                )
                .map_err(Error::ReadingPointers)?;
            for l1_index in 0..header.l1_size as usize {
                let l2_addr_disk = *l1_table.get(l1_index).ok_or(Error::InvalidIndex)?;
                if l2_addr_disk != 0 {
                    // Add a reference to the L2 table cluster itself.
                    add_ref(refcounts, cluster_size, l2_addr_disk)?;

                    // Read the raw L2 table (no mask) so compressed entries can be decoded
                    // properly; a compressed entry encodes a byte offset + sector count, not a
                    // cluster address, so masking it as a plain pointer would refcount a garbage
                    // cluster and corrupt the refcount table.
                    let cluster_bits = u64::from(header.cluster_bits);
                    let l2_table = raw_file
                        .read_pointer_table(
                            l2_addr_disk,
                            cluster_size / size_of::<u64>() as u64,
                            None,
                        )
                        .map_err(Error::ReadingPointers)?;
                    for l2_entry in l2_table {
                        if l2_entry == 0 {
                            continue;
                        }
                        if l2_entry & COMPRESSED_FLAG != 0 {
                            // A compressed cluster's payload may span two host clusters, each of
                            // which is reference-counted independently.
                            for host in compressed_host_clusters(l2_entry, cluster_bits) {
                                add_ref(refcounts, cluster_size, host)?;
                            }
                        } else if l2_entry & L2_TABLE_OFFSET_MASK != 0 {
                            add_ref(refcounts, cluster_size, l2_entry & L2_TABLE_OFFSET_MASK)?;
                        }
                        // else: a zero cluster without preallocated storage references nothing.
                    }
                }
            }

            Ok(())
        }

        // Add references to the top-level refcount table clusters.
        fn set_refcount_table_refcounts(
            refcounts: &mut [u16],
            header: QcowHeader,
            cluster_size: u64,
        ) -> Result<()> {
            let refcount_table_offset = header.refcount_table_offset;
            for i in 0..header.refcount_table_clusters as u64 {
                add_ref(
                    refcounts,
                    cluster_size,
                    refcount_table_offset + i * cluster_size,
                )?;
            }
            Ok(())
        }

        // Allocate clusters for refblocks.
        // This needs to be done last so that we have the correct refcounts for all other
        // clusters.
        fn alloc_refblocks(
            refcounts: &mut [u16],
            cluster_size: u64,
            refblock_clusters: u64,
            pointers_per_cluster: u64,
        ) -> Result<Vec<u64>> {
            let refcount_table_entries = refblock_clusters.div_ceil(pointers_per_cluster);
            let mut ref_table = vec![0; refcount_table_entries as usize];
            let mut first_free_cluster: u64 = 0;
            for refblock_addr in &mut ref_table {
                loop {
                    if first_free_cluster >= refcounts.len() as u64 {
                        return Err(Error::NotEnoughSpaceForRefcounts);
                    }
                    if refcounts[first_free_cluster as usize] == 0 {
                        break;
                    }
                    first_free_cluster += 1;
                }

                *refblock_addr = first_free_cluster * cluster_size;
                add_ref(refcounts, cluster_size, *refblock_addr)?;

                first_free_cluster += 1;
            }

            Ok(ref_table)
        }

        // Write the updated reference count blocks and reftable.
        fn write_refblocks(
            refcounts: &[u16],
            mut header: QcowHeader,
            ref_table: &[u64],
            raw_file: &mut QcowRawFile,
            refcount_block_entries: u64,
        ) -> Result<()> {
            // Rewrite the header with lazy refcounts enabled while we are rebuilding the tables.
            header.compatible_features |= COMPATIBLE_FEATURES_LAZY_REFCOUNTS;
            raw_file
                .file_mut()
                .seek(SeekFrom::Start(0))
                .map_err(Error::SeekingFile)?;
            header.write_to(raw_file.file_mut())?;

            for (i, refblock_addr) in ref_table.iter().enumerate() {
                // Write a block of refcounts to the location indicated by refblock_addr.
                let refblock_start = i * (refcount_block_entries as usize);
                let refblock_end = min(
                    refcounts.len(),
                    refblock_start + refcount_block_entries as usize,
                );
                let refblock = &refcounts[refblock_start..refblock_end];
                raw_file
                    .write_refcount_block(*refblock_addr, refblock)
                    .map_err(Error::WritingHeader)?;

                // If this is the last (partial) cluster, pad it out to a full refblock cluster.
                if refblock.len() < refcount_block_entries as usize {
                    let refblock_padding =
                        vec![0u16; refcount_block_entries as usize - refblock.len()];
                    raw_file
                        .write_refcount_block(
                            *refblock_addr + refblock.len() as u64 * 2,
                            &refblock_padding,
                        )
                        .map_err(Error::WritingHeader)?;
                }
            }

            // Rewrite the top-level refcount table.
            raw_file
                .write_pointer_table(header.refcount_table_offset, ref_table, 0)
                .map_err(Error::WritingHeader)?;

            // Rewrite the header again, now with lazy refcounts disabled.
            header.compatible_features &= !COMPATIBLE_FEATURES_LAZY_REFCOUNTS;
            raw_file
                .file_mut()
                .seek(SeekFrom::Start(0))
                .map_err(Error::SeekingFile)?;
            header.write_to(raw_file.file_mut())?;

            Ok(())
        }

        let cluster_size = raw_file.cluster_size();

        let file_size = raw_file
            .file_mut()
            .metadata()
            .map_err(Error::GettingFileSize)?
            .len();

        let refcount_bits = 1u64 << header.refcount_order;
        let refcount_bytes = refcount_bits.div_ceil(8);
        let refcount_block_entries = cluster_size / refcount_bytes;
        let pointers_per_cluster = cluster_size / size_of::<u64>() as u64;
        let data_clusters = header.size.div_ceil(cluster_size);
        let l2_clusters = data_clusters.div_ceil(pointers_per_cluster);
        let l1_clusters = l2_clusters.div_ceil(cluster_size);
        let header_clusters = (size_of::<QcowHeader>() as u64).div_ceil(cluster_size);
        let max_clusters = data_clusters + l2_clusters + l1_clusters + header_clusters;
        let mut max_valid_cluster_index = max_clusters;
        let refblock_clusters = max_valid_cluster_index.div_ceil(refcount_block_entries);
        let reftable_clusters = refblock_clusters.div_ceil(pointers_per_cluster);
        // Account for refblocks and the ref table size needed to address them.
        let refblocks_for_refs =
            (refblock_clusters + reftable_clusters).div_ceil(refcount_block_entries);
        let reftable_clusters_for_refs = refblocks_for_refs.div_ceil(refcount_block_entries);
        max_valid_cluster_index += refblock_clusters + reftable_clusters;
        max_valid_cluster_index += refblocks_for_refs + reftable_clusters_for_refs;

        if max_valid_cluster_index > MAX_RAM_POINTER_TABLE_SIZE {
            return Err(Error::InvalidRefcountTableSize(max_valid_cluster_index));
        }

        let max_valid_cluster_offset = max_valid_cluster_index * cluster_size;
        if max_valid_cluster_offset < file_size - cluster_size {
            return Err(Error::InvalidRefcountTableSize(max_valid_cluster_offset));
        }

        let mut refcounts = vec![0; max_valid_cluster_index as usize];

        // Find all references clusters and rebuild refcounts.
        set_header_refcount(&mut refcounts, cluster_size)?;
        set_l1_refcounts(&mut refcounts, header.clone(), cluster_size)?;
        set_data_refcounts(&mut refcounts, header.clone(), cluster_size, raw_file)?;
        set_refcount_table_refcounts(&mut refcounts, header.clone(), cluster_size)?;

        // Allocate clusters to store the new reference count blocks.
        let ref_table = alloc_refblocks(
            &mut refcounts,
            cluster_size,
            refblock_clusters,
            pointers_per_cluster,
        )?;

        // Write updated reference counts and point the reftable at them.
        write_refblocks(
            &refcounts,
            header,
            &ref_table,
            raw_file,
            refcount_block_entries,
        )
    }

    // Limits the range so that it doesn't exceed the virtual size of the file.
    fn limit_range_file(&self, address: u64, count: usize) -> usize {
        if address.checked_add(count as u64).is_none() || address > self.virtual_size() {
            return 0;
        }
        min(count as u64, self.virtual_size() - address) as usize
    }

    // Limits the range so that it doesn't overflow the end of a cluster.
    fn limit_range_cluster(&self, address: u64, count: usize) -> usize {
        let offset: u64 = self.raw_file.cluster_offset(address);
        let limit = self.raw_file.cluster_size() - offset;
        min(count as u64, limit) as usize
    }

    // Gets the maximum virtual size of this image.
    fn virtual_size(&self) -> u64 {
        self.header.size
    }

    // Gets the offset of `address` in the L1 table.
    fn l1_address_offset(&self, address: u64) -> u64 {
        let l1_index = self.l1_table_index(address);
        l1_index * size_of::<u64>() as u64
    }

    // Gets the offset of `address` in the L1 table.
    fn l1_table_index(&self, address: u64) -> u64 {
        (address / self.raw_file.cluster_size()) / self.l2_entries
    }

    // Gets the offset of `address` in the L2 table.
    fn l2_table_index(&self, address: u64) -> u64 {
        (address / self.raw_file.cluster_size()) % self.l2_entries
    }

    // Resolves how the cluster containing the given guest address is stored in the host file. If
    // the L1, L2, or data cluster has yet to be allocated, returns `ClusterData::Unallocated`.
    fn file_offset_read(&mut self, address: u64) -> std::io::Result<ClusterData> {
        if address >= self.virtual_size() {
            return Err(std::io::Error::from_raw_os_error(EINVAL));
        }

        let l1_index = self.l1_table_index(address) as usize;
        let l2_addr_disk = *self
            .l1_table
            .get(l1_index)
            .ok_or_else(|| std::io::Error::from_raw_os_error(EINVAL))?;

        if l2_addr_disk == 0 {
            // Reading from an unallocated cluster will return zeros.
            return Ok(ClusterData::Unallocated);
        }

        let l2_index = self.l2_table_index(address) as usize;

        if !self.l2_cache.contains_key(&l1_index) {
            // Not in the cache.
            let table = VecCache::from_vec(self.load_l2_table(l2_addr_disk)?);

            let l1_table = &self.l1_table;
            let raw_file = &mut self.raw_file;
            self.l2_cache.insert(l1_index, table, |index, evicted| {
                raw_file.write_pointer_table(
                    l1_table[index],
                    evicted.get_values(),
                    CLUSTER_USED_FLAG,
                )
            })?;
        };

        let cluster_addr = self.l2_cache.get(&l1_index).unwrap()[l2_index];
        if cluster_addr == 0 {
            return Ok(ClusterData::Unallocated);
        }
        if cluster_addr & COMPRESSED_FLAG != 0 {
            return Ok(ClusterData::Compressed(cluster_addr));
        }
        if cluster_addr & ZERO_FLAG != 0 {
            return Ok(ClusterData::Zero);
        }
        Ok(ClusterData::Plain(
            (cluster_addr & !SHARED_FLAG) + self.raw_file.cluster_offset(address),
        ))
    }

    // Gets the offset of the given guest address in the host file. If L1, L2, or data clusters
    // need to be allocated, they will be. `overwrite_len` is the number of bytes starting at
    // `address` that the caller promises to write at the returned offset before the cluster can
    // be read again; if that covers the whole cluster, a newly allocated cluster is not filled
    // with the old contents (backing file data or decompressed data), since every byte of it
    // would be overwritten anyway. Callers that don't write through the returned offset must
    // pass 0.
    fn file_offset_write(&mut self, address: u64, overwrite_len: usize) -> std::io::Result<u64> {
        if address >= self.virtual_size() {
            return Err(std::io::Error::from_raw_os_error(EINVAL));
        }

        let l1_index = self.l1_table_index(address) as usize;
        let l2_addr_disk = *self
            .l1_table
            .get(l1_index)
            .ok_or_else(|| std::io::Error::from_raw_os_error(EINVAL))?;
        let l2_index = self.l2_table_index(address) as usize;

        let mut set_refcounts = Vec::new();

        if !self.l2_cache.contains_key(&l1_index) {
            // Not in the cache.
            let l2_table = if l2_addr_disk == 0 {
                // Allocate a new cluster to store the L2 table and update the L1 table to point
                // to the new table.
                let new_addr: u64 = self.get_new_cluster(None)?;
                // The cluster refcount starts at one meaning it is used but doesn't need COW.
                set_refcounts.push((new_addr, 1));
                self.l1_table[l1_index] = new_addr;
                VecCache::new(self.l2_entries as usize)
            } else {
                VecCache::from_vec(self.load_l2_table(l2_addr_disk)?)
            };
            let l1_table = &self.l1_table;
            let raw_file = &mut self.raw_file;
            self.l2_cache.insert(l1_index, l2_table, |index, evicted| {
                raw_file.write_pointer_table(
                    l1_table[index],
                    evicted.get_values(),
                    CLUSTER_USED_FLAG,
                )
            })?;
        }

        // True when the caller will overwrite every byte of this cluster through the returned
        // offset, so a newly allocated cluster need not be filled with the old contents — they
        // could never be read.
        let overwrites_cluster = self.raw_file.cluster_offset(address) == 0
            && overwrite_len as u64 >= self.raw_file.cluster_size();

        let cluster_addr = match self.l2_cache.get(&l1_index).unwrap()[l2_index] {
            0 => {
                let initial_data = if overwrites_cluster {
                    // Newly allocated clusters read back as zeroes, so there is no need to fill
                    // in contents that are about to be overwritten.
                    None
                } else if let Some(backing) = self.backing_file.as_mut() {
                    let cluster_size = self.raw_file.cluster_size();
                    let cluster_begin = address - (address % cluster_size);
                    let mut cluster_data = vec![0u8; cluster_size as usize];
                    let volatile_slice = VolatileSlice::new(&mut cluster_data);
                    backing.read_exact_at_volatile(volatile_slice, cluster_begin)?;
                    Some(cluster_data)
                } else {
                    None
                };
                // Need to allocate a data cluster
                let cluster_addr = self.append_data_cluster(initial_data)?;
                self.update_cluster_addr(l1_index, l2_index, cluster_addr, &mut set_refcounts)?;
                cluster_addr
            }
            entry if entry & COMPRESSED_FLAG != 0 => {
                // Copy-on-write from a compressed cluster: decompress it into a freshly allocated
                // uncompressed cluster and repoint the L2 entry there (clearing the compressed
                // descriptor), unless the caller overwrites the whole cluster — then hand out a
                // zeroed cluster and skip the decompression. Fill the new cluster before
                // releasing the old compressed host storage so it doesn't leak. Refcounts are per
                // host cluster, so storage shared with a neighbouring compressed cluster is only
                // reclaimed once its last referrer releases it.
                let initial_data = if overwrites_cluster {
                    None
                } else {
                    Some(self.read_and_decompress_cluster(entry)?)
                };
                let cluster_addr = self.append_data_cluster(initial_data)?;
                self.update_cluster_addr(l1_index, l2_index, cluster_addr, &mut set_refcounts)?;
                self.decompressed_clusters.retain(|(key, _)| *key != entry);
                self.unref_compressed_cluster(entry)?;
                cluster_addr
            }
            // COMPRESSED is tested before ZERO, everywhere this pair is matched. A compressed
            // L2 descriptor encodes a BYTE offset in its low bits, so bit 0 -- which is all
            // ZERO_FLAG is -- is set for about half of all compressed clusters. Test ZERO first
            // and such a cluster is mistaken for a zero cluster: here that hands back a freshly
            // zeroed cluster instead of decompressing, which loses the data outright.
            entry if entry & ZERO_FLAG != 0 => {
                // Writing into a zero cluster: it has no storage, so allocate a fresh cluster.
                // Newly allocated clusters read back as zeroes, which is exactly what the zero
                // cluster held, so no initial contents are needed either way.
                let cluster_addr = self.append_data_cluster(None)?;
                self.update_cluster_addr(l1_index, l2_index, cluster_addr, &mut set_refcounts)?;
                cluster_addr
            }
            entry if entry & SHARED_FLAG != 0 => {
                // An internal snapshot keeps the old cluster.
                let shared = entry & !SHARED_FLAG;
                let initial_data = if overwrites_cluster {
                    None
                } else {
                    let mut data = vec![0u8; self.raw_file.cluster_size() as usize];
                    self.raw_file
                        .file()
                        .read_exact_at_volatile(VolatileSlice::new(&mut data), shared)?;
                    Some(data)
                };
                let cluster_addr = self.append_data_cluster(initial_data)?;
                self.update_cluster_addr(l1_index, l2_index, cluster_addr, &mut set_refcounts)?;
                let refcount = self.shared_refcount(shared)?;
                set_refcounts.push((shared, refcount - 1));
                cluster_addr
            }
            a => a,
        };

        for (addr, count) in set_refcounts {
            let mut newly_unref = self.set_cluster_refcount(addr, count)?;
            self.unref_clusters.append(&mut newly_unref);
        }

        Ok(cluster_addr + self.raw_file.cluster_offset(address))
    }

    // Updates the l1 and l2 tables to point to the new `cluster_addr`.
    fn update_cluster_addr(
        &mut self,
        l1_index: usize,
        l2_index: usize,
        cluster_addr: u64,
        set_refcounts: &mut Vec<(u64, u16)>,
    ) -> io::Result<()> {
        if !self.l2_cache.get(&l1_index).unwrap().dirty() {
            // Free the previously used cluster if one exists. Modified tables are always
            // witten to new clusters so the L1 table can be committed to disk after they
            // are and L1 never points at an invalid table.
            // The index must be valid from when it was insterted.
            let addr = self.l1_table[l1_index];
            if addr != 0 {
                let refcount = if self.has_snapshots {
                    self.shared_refcount(addr)?
                } else {
                    1
                };
                // A table that an internal snapshot shares stays with the snapshot. What the table
                // references has been counted for both of them since the snapshot was made.
                if refcount == 1 {
                    self.unref_clusters.push(addr);
                }
                set_refcounts.push((addr, refcount - 1));
            }

            // Allocate a new cluster to store the L2 table and update the L1 table to point
            // to the new table. The cluster will be written when the cache is flushed, no
            // need to copy the data now.
            let new_addr: u64 = self.get_new_cluster(None)?;
            // The cluster refcount starts at one indicating it is used but doesn't need
            // COW.
            set_refcounts.push((new_addr, 1));
            self.l1_table[l1_index] = new_addr;
        }
        // 'unwrap' is OK because it was just added.
        self.l2_cache.get_mut(&l1_index).unwrap()[l2_index] = cluster_addr;
        Ok(())
    }

    // The refcount of a cluster that is in use.
    fn shared_refcount(&mut self, address: u64) -> io::Result<u16> {
        match self
            .refcounts
            .get_cluster_refcount(&mut self.raw_file, address)
        {
            Ok(refcount) if refcount != 0 => Ok(refcount),
            _ => Err(io::Error::from_raw_os_error(EINVAL)),
        }
    }

    // Gives the image its own copy of the (cached) L2 table when an internal snapshot has it too.
    fn unshare_l2_table(&mut self, l1_index: usize, l2_index: usize) -> io::Result<()> {
        // A dirty table is at a place of its own already.
        if !self.has_snapshots || self.l2_cache.get(&l1_index).unwrap().dirty() {
            return Ok(());
        }
        if self.shared_refcount(self.l1_table[l1_index])? == 1 {
            return Ok(());
        }
        let entry = self.l2_cache.get(&l1_index).unwrap()[l2_index];
        let mut set_refcounts = Vec::new();
        self.update_cluster_addr(l1_index, l2_index, entry, &mut set_refcounts)?;
        for (addr, count) in set_refcounts {
            let mut newly_unref = self.set_cluster_refcount(addr, count)?;
            self.unref_clusters.append(&mut newly_unref);
        }
        Ok(())
    }

    // Reads an L2 table and marks what internal snapshots share.
    fn load_l2_table(&mut self, cluster_addr: u64) -> io::Result<Vec<u64>> {
        let mut table = Self::read_l2_cluster(&mut self.raw_file, cluster_addr)?;
        if self.has_snapshots {
            // `OFLAG_COPIED` says the same, but only when whoever wrote the image kept it right.
            for entry in &mut table {
                if *entry != 0
                    && *entry & (COMPRESSED_FLAG | ZERO_FLAG) == 0
                    && self.shared_refcount(*entry)? > 1
                {
                    *entry |= SHARED_FLAG;
                }
            }
        }
        Ok(table)
    }

    // Allocate a new cluster and return its offset within the raw file.
    fn get_new_cluster(&mut self, initial_data: Option<Vec<u8>>) -> std::io::Result<u64> {
        // First use a pre allocated cluster if one is available.
        if let Some(free_cluster) = self.avail_clusters.pop() {
            if let Some(initial_data) = initial_data {
                self.raw_file.write_cluster(free_cluster, initial_data)?;
            } else {
                self.raw_file.zero_cluster(free_cluster)?;
            }
            self.dirty_data = true;
            return Ok(free_cluster);
        }

        let max_valid_cluster_offset = self.refcounts.max_valid_cluster_offset();
        if let Some(new_cluster) = self.raw_file.add_cluster_end(max_valid_cluster_offset)? {
            // Mark file growth immediately after extending the backing file so a failure
            // in write_cluster() below cannot drop the pending sync_all() requirement.
            self.dirty_data = true;
            self.file_grew = true;
            if let Some(initial_data) = initial_data {
                self.raw_file.write_cluster(new_cluster, initial_data)?;
            }
            Ok(new_cluster)
        } else {
            error!("No free clusters in get_new_cluster()");
            Err(std::io::Error::from_raw_os_error(ENOSPC))
        }
    }

    // Allocate and initialize a new data cluster. Returns the offset of the
    // cluster in to the file on success.
    fn append_data_cluster(&mut self, initial_data: Option<Vec<u8>>) -> std::io::Result<u64> {
        let new_addr: u64 = self.get_new_cluster(initial_data)?;
        // The cluster refcount starts at one indicating it is used but doesn't need COW.
        let mut newly_unref = self.set_cluster_refcount(new_addr, 1)?;
        self.unref_clusters.append(&mut newly_unref);
        Ok(new_addr)
    }

    // Deallocate the storage for the cluster starting at `address`.
    // Any future reads of this cluster will return all zeroes (or the backing file, if in use).
    fn deallocate_cluster(&mut self, address: u64) -> std::io::Result<()> {
        if address >= self.virtual_size() {
            return Err(std::io::Error::from_raw_os_error(EINVAL));
        }

        let l1_index = self.l1_table_index(address) as usize;
        let l2_addr_disk = *self
            .l1_table
            .get(l1_index)
            .ok_or_else(|| std::io::Error::from_raw_os_error(EINVAL))?;
        let l2_index = self.l2_table_index(address) as usize;

        if l2_addr_disk == 0 {
            // The whole L2 table for this address is not allocated yet,
            // so the cluster must also be unallocated.
            return Ok(());
        }

        if !self.l2_cache.contains_key(&l1_index) {
            // Not in the cache.
            let table = VecCache::from_vec(self.load_l2_table(l2_addr_disk)?);
            let l1_table = &self.l1_table;
            let raw_file = &mut self.raw_file;
            self.l2_cache.insert(l1_index, table, |index, evicted| {
                raw_file.write_pointer_table(
                    l1_table[index],
                    evicted.get_values(),
                    CLUSTER_USED_FLAG,
                )
            })?;
        }

        let cluster_addr = self.l2_cache.get(&l1_index).unwrap()[l2_index];
        if cluster_addr == 0 {
            // This cluster is already unallocated; nothing to do.
            return Ok(());
        }
        // The entry is changed in place below, which a table of a snapshot must not be.
        self.unshare_l2_table(l1_index, l2_index)?;
        // COMPRESSED before ZERO: a compressed descriptor encodes a byte offset in its low bits,
        // so bit 0 (ZERO_FLAG) is set for about half of them. Testing ZERO first drops the mapping
        // without releasing the compressed host storage -- a leak that grows with every discard.
        if cluster_addr & COMPRESSED_FLAG != 0 {
            // Drop the mapping so the range reads back as zeroes, then release the compressed host
            // storage so it doesn't leak. Refcounts are per host cluster, so storage shared with a
            // neighbouring compressed cluster is only reclaimed once its last referrer releases it.
            self.l2_cache.get_mut(&l1_index).unwrap()[l2_index] = 0;
            self.decompressed_clusters
                .retain(|(key, _)| *key != cluster_addr);
            self.unref_compressed_cluster(cluster_addr)?;
            return Ok(());
        }

        if cluster_addr & ZERO_FLAG != 0 {
            // A zero cluster owns no storage; just drop the mapping.
            self.l2_cache.get_mut(&l1_index).unwrap()[l2_index] = 0;
            return Ok(());
        }

        let cluster_addr = cluster_addr & !SHARED_FLAG;
        // Decrement the refcount.
        let refcount = self
            .refcounts
            .get_cluster_refcount(&mut self.raw_file, cluster_addr)
            .map_err(|_| std::io::Error::from_raw_os_error(EINVAL))?;
        if refcount == 0 {
            return Err(std::io::Error::from_raw_os_error(EINVAL));
        }

        let new_refcount = refcount - 1;
        let mut newly_unref = self.set_cluster_refcount(cluster_addr, new_refcount)?;
        self.unref_clusters.append(&mut newly_unref);

        // Rewrite the L2 entry to remove the cluster mapping.
        // unwrap is safe as we just checked/inserted this entry.
        self.l2_cache.get_mut(&l1_index).unwrap()[l2_index] = 0;

        if new_refcount == 0 {
            let cluster_size = self.raw_file.cluster_size();
            // This cluster is no longer in use; deallocate the storage.
            // The underlying FS may not support FALLOC_FL_PUNCH_HOLE,
            // so don't treat an error as fatal.  Future reads will return zeros anyways.
            let _ = self.raw_file.file().punch_hole(cluster_addr, cluster_size);
            self.unref_clusters.push(cluster_addr);
        }
        Ok(())
    }

    // Turns the cluster containing `address` into a qcow2 zero cluster: its host storage (plain or
    // compressed) is released and the L2 entry becomes `ZERO_FLAG`, so the cluster reads back as
    // zeroes regardless of the backing file. Allocates the L2 table if the address has none yet
    // (an unallocated cluster would otherwise still show the backing file's contents).
    fn mark_cluster_zero(&mut self, address: u64) -> std::io::Result<()> {
        if address >= self.virtual_size() {
            return Err(std::io::Error::from_raw_os_error(EINVAL));
        }
        // Release whatever storage the cluster has and drop the mapping to 0 (a no-op for
        // unallocated clusters).
        self.deallocate_cluster(address)?;

        let l1_index = self.l1_table_index(address) as usize;
        let l2_addr_disk = *self
            .l1_table
            .get(l1_index)
            .ok_or_else(|| std::io::Error::from_raw_os_error(EINVAL))?;
        let l2_index = self.l2_table_index(address) as usize;
        let mut set_refcounts = Vec::new();

        if !self.l2_cache.contains_key(&l1_index) {
            let l2_table = if l2_addr_disk == 0 {
                let new_addr: u64 = self.get_new_cluster(None)?;
                set_refcounts.push((new_addr, 1));
                self.l1_table[l1_index] = new_addr;
                VecCache::new(self.l2_entries as usize)
            } else {
                VecCache::from_vec(self.load_l2_table(l2_addr_disk)?)
            };
            let l1_table = &self.l1_table;
            let raw_file = &mut self.raw_file;
            self.l2_cache.insert(l1_index, l2_table, |index, evicted| {
                raw_file.write_pointer_table(
                    l1_table[index],
                    evicted.get_values(),
                    CLUSTER_USED_FLAG,
                )
            })?;
        }

        self.update_cluster_addr(l1_index, l2_index, ZERO_FLAG, &mut set_refcounts)?;

        for (addr, count) in set_refcounts {
            let mut newly_unref = self.set_cluster_refcount(addr, count)?;
            self.unref_clusters.append(&mut newly_unref);
        }
        Ok(())
    }

    // Fill a range of `length` bytes starting at `address` with zeroes.
    // Any future reads of this range will return all zeroes.
    // If there is no backing file, this will deallocate cluster storage when possible.
    fn zero_bytes(&mut self, address: u64, length: usize) -> std::io::Result<()> {
        let write_count: usize = self.limit_range_file(address, length);
        if write_count > 0 {
            self.dirty_data = true;
        }

        let mut nwritten: usize = 0;
        while nwritten < write_count {
            let curr_addr = address + nwritten as u64;
            let count = self.limit_range_cluster(curr_addr, write_count - nwritten);

            if count == self.raw_file.cluster_size() as usize {
                if self.backing_file.is_none() {
                    // Full cluster and no backing file in use - deallocate the storage.
                    self.deallocate_cluster(curr_addr)?;
                } else {
                    // Full cluster with a backing file: the range must read as zeroes rather than
                    // the backing contents, but that does not need a host cluster full of zeroes.
                    // Writing zeroes here is what turned every guest discard (fstrim of a mostly
                    // empty 40 GB root fs) into ~33 GB of allocated overlay. Use a qcow2 zero
                    // cluster instead: no storage, reads back as zeroes.
                    self.mark_cluster_zero(curr_addr)?;
                }
            } else {
                // Partial cluster - zero out the relevant bytes.
                let offset = if self.backing_file.is_some() {
                    // There is a backing file, so we need to allocate a cluster in order to
                    // zero out the hole-punched bytes such that the backing file contents do not
                    // show through.
                    Some(self.file_offset_write(curr_addr, count)?)
                } else {
                    match self.file_offset_read(curr_addr)? {
                        // Copied first if an internal snapshot has it too.
                        ClusterData::Plain(_) => Some(self.file_offset_write(curr_addr, count)?),
                        // Any space in unallocated clusters can be left alone, since
                        // unallocated clusters already read back as zeroes.
                        ClusterData::Unallocated => None,
                        // Zero clusters already read back as zeroes.
                        ClusterData::Zero => None,
                        // Materialize the compressed cluster to an uncompressed one so the
                        // requested bytes can be zeroed in place.
                        ClusterData::Compressed(_) => {
                            Some(self.file_offset_write(curr_addr, count)?)
                        }
                    }
                };
                if let Some(offset) = offset {
                    // Partial cluster - zero it out.
                    self.raw_file.file().write_zeroes_all_at(offset, count)?;
                }
            }

            nwritten += count;
        }
        Ok(())
    }

    // Reads an L2 cluster from the disk, returning an error if the file can't be read.
    //
    // Uncompressed entries are masked down to their host cluster offset. Compressed entries are
    // kept as their raw value (including the compressed flag and the encoded offset/size), so the
    // read and write paths can recognize and decode them. `write_pointer_table` leaves compressed
    // entries untouched (it neither sets nor strips their flags), so the descriptor is preserved
    // across cache flushes. Any stray `CLUSTER_USED_FLAG` (bit 63) introduced by an older buggy
    // write is stripped on write-back, since the qcow2 spec forbids `OFLAG_COPIED` on compressed
    // clusters.
    fn read_l2_cluster(raw_file: &mut QcowRawFile, cluster_addr: u64) -> std::io::Result<Vec<u64>> {
        let file_values = raw_file.read_pointer_cluster(cluster_addr, None)?;
        Ok(file_values
            .iter()
            .map(|entry| {
                if entry & COMPRESSED_FLAG != 0 {
                    *entry
                } else if entry & ZERO_FLAG != 0 {
                    // Zero cluster. A preallocated host offset (qemu `preallocation=`) is not
                    // tracked here; the cluster reads as zeroes either way.
                    ZERO_FLAG
                } else {
                    *entry & L2_TABLE_OFFSET_MASK
                }
            })
            .collect())
    }

    // Releases the host storage backing the compressed cluster described by `l2_entry` by
    // decrementing the refcount of every host cluster its payload spans. qemu-assigned refcounts
    // already account for compressed clusters that share a host cluster, so a shared cluster is
    // only freed once its last referrer releases it. Any host cluster whose refcount reaches zero
    // is scheduled for hole-punching and reuse after the next metadata sync — punching earlier
    // could zero data the on-disk tables still reference. This is what prevents compressed
    // clusters from leaking when they are copied-on-write or unmapped.
    fn unref_compressed_cluster(&mut self, l2_entry: u64) -> std::io::Result<()> {
        let cluster_bits = u64::from(self.header.cluster_bits);
        for host in compressed_host_clusters(l2_entry, cluster_bits) {
            let refcount = self
                .refcounts
                .get_cluster_refcount(&mut self.raw_file, host)
                .map_err(|_| std::io::Error::from_raw_os_error(EINVAL))?;
            if refcount == 0 {
                // Nothing references this host cluster (already released, or shared accounting
                // drove it to zero on a neighbour). Leave it alone.
                continue;
            }
            let new_refcount = refcount - 1;
            let mut newly_unref = self.set_cluster_refcount(host, new_refcount)?;
            self.unref_clusters.append(&mut newly_unref);
            if new_refcount == 0 {
                // No compressed cluster references this host cluster anymore. Defer both the
                // hole-punch and the reuse to the next metadata sync: until then the on-disk L2
                // tables may still point at this data, and punching it now would corrupt the
                // image if crosvm crashed before the sync.
                self.punch_clusters.push(host);
                self.unref_clusters.push(host);
            }
        }
        Ok(())
    }

    // Reads the raw compressed payload of the cluster identified by `l2_entry` from the file. The
    // returned buffer is the exact byte length encoded in the descriptor and still compressed;
    // decoding it is pure CPU work handled by `decompress_cluster_into` (so it can be offloaded).
    fn read_compressed_bytes(&mut self, l2_entry: u64) -> std::io::Result<Vec<u8>> {
        let cluster_bits = u64::from(self.header.cluster_bits);

        // Decode the compressed cluster descriptor (see the qcow2 specification).
        let (coffset, csize) = decode_compressed_descriptor(l2_entry, cluster_bits);

        let mut compressed = vec![0u8; csize as usize];
        if let Err(e) = self
            .raw_file
            .file()
            .read_exact_at_volatile(VolatileSlice::new(&mut compressed), coffset)
        {
            error!(
                "qcow: reading {} compressed bytes at {:#x} failed (l2_entry={:#x}, \
                 cluster_bits={}): {}",
                csize, coffset, l2_entry, cluster_bits, e
            );
            return Err(e);
        }
        Ok(compressed)
    }

    // Reads and decompresses a single compressed cluster given its raw L2 entry. Returns a buffer
    // exactly one cluster in size; if the decompressed stream is shorter the remainder is zeroed.
    fn read_and_decompress_cluster(&mut self, l2_entry: u64) -> std::io::Result<Vec<u8>> {
        let cluster_size = self.raw_file.cluster_size() as usize;
        let compression_type = self.header.compression_type;
        let compressed = self.read_compressed_bytes(l2_entry)?;

        let mut out = vec![0u8; cluster_size];
        if let Err(e) = decompress_cluster_into(compression_type, &compressed, &mut out) {
            error!(
                "qcow: decompressing cluster failed (compression_type={}, l2_entry={:#x}, \
                 csize={}): {}",
                compression_type,
                l2_entry,
                compressed.len(),
                e
            );
            return Err(e);
        }
        Ok(out)
    }

    // Number of clusters the decompressed-cluster LRU cache can hold (at least one).
    fn decompressed_cache_capacity(&self) -> usize {
        max(
            1,
            (DECOMPRESSED_CLUSTER_CACHE_BYTES / self.raw_file.cluster_size()) as usize,
        )
    }

    // Inserts an already-decompressed cluster at the front of the LRU, evicting least-recently-used
    // entries to stay within the cache bound. A no-op refresh if the key is already cached (the
    // freshly decoded copy is discarded); callers that pre-decode filter cached keys out first.
    fn insert_decompressed_cluster(&mut self, l2_entry: u64, data: Vec<u8>) {
        if let Some(pos) = self
            .decompressed_clusters
            .iter()
            .position(|(key, _)| *key == l2_entry)
        {
            if pos != 0 {
                let hit = self.decompressed_clusters.remove(pos).unwrap();
                self.decompressed_clusters.push_front(hit);
            }
            return;
        }
        let max_entries = self.decompressed_cache_capacity();
        while self.decompressed_clusters.len() >= max_entries {
            self.decompressed_clusters.pop_back();
        }
        self.decompressed_clusters.push_front((l2_entry, data));
    }

    // Ensures the decompressed contents of the compressed cluster identified by `l2_entry` are
    // cached, moved to the front of the LRU so `decompressed_clusters.front()` returns them.
    fn ensure_decompressed_cluster(&mut self, l2_entry: u64) -> std::io::Result<()> {
        if self
            .decompressed_clusters
            .iter()
            .any(|(key, _)| *key == l2_entry)
        {
            self.insert_decompressed_cluster(l2_entry, Vec::new());
            return Ok(());
        }
        let data = self.read_and_decompress_cluster(l2_entry)?;
        self.insert_decompressed_cluster(l2_entry, data);
        Ok(())
    }

    // Pre-decodes, in parallel, the compressed clusters that a read of `count` bytes at `address`
    // will touch but that are not already in the LRU cache. Reads their compressed payloads (a
    // serial `&mut self` step) then decompresses them concurrently across worker threads and
    // populates the cache, so the subsequent copy loop hits the cache instead of decoding serially.
    // Bounded to the cache capacity: any excess compressed clusters fall through to inline decode.
    fn prefetch_compressed_clusters(&mut self, address: u64, count: usize) -> std::io::Result<()> {
        let read_count = self.limit_range_file(address, count);
        let capacity = self.decompressed_cache_capacity();

        // Collect the distinct, not-yet-cached compressed L2 entries this request will touch.
        let mut pending: Vec<u64> = Vec::new();
        let mut scanned = 0usize;
        while scanned < read_count && pending.len() < capacity {
            let curr_addr = address + scanned as u64;
            let seg = self.limit_range_cluster(curr_addr, read_count - scanned);
            if let ClusterData::Compressed(l2_entry) = self.file_offset_read(curr_addr)? {
                let cached = self
                    .decompressed_clusters
                    .iter()
                    .any(|(key, _)| *key == l2_entry);
                if !cached && !pending.contains(&l2_entry) {
                    pending.push(l2_entry);
                }
            }
            scanned += seg;
        }

        // Fewer than two clusters to decode: the copy loop's inline path is already optimal.
        if pending.len() < 2 {
            return Ok(());
        }

        // Read the compressed payloads (serial file I/O), then decode them in parallel.
        let mut jobs = Vec::with_capacity(pending.len());
        for l2_entry in pending {
            let compressed = self.read_compressed_bytes(l2_entry)?;
            jobs.push((l2_entry, compressed));
        }
        let compression_type = self.header.compression_type;
        let cluster_size = self.raw_file.cluster_size() as usize;
        let decoded = decompress_clusters_parallel(compression_type, cluster_size, jobs)?;
        for (l2_entry, data) in decoded {
            self.insert_decompressed_cluster(l2_entry, data);
        }
        Ok(())
    }

    // Set the refcount for a cluster with the given address.
    // Returns a list of any refblocks that can be reused, this happens when a refblock is moved,
    // the old location can be reused.
    //
    // Assigning one refcount can copy-on-write the refblock that holds it: the old refblock cluster
    // is dropped (and must be marked free, refcount 0, or `qemu-img check` reports it as a leaked
    // cluster) and a new refblock cluster may be allocated (and must be reserved, refcount 1). Both
    // of those refcount updates can in turn COW further refblocks, so the assignments are driven
    // from a worklist until it drains. Each refblock is dirtied on first touch and won't COW again
    // this cycle, and a cluster is only ever scheduled to be freed once, so this converges.
    fn set_cluster_refcount(&mut self, address: u64, refcount: u16) -> std::io::Result<Vec<u64>> {
        // Clusters dropped by refblock COW, handed back to the caller for reuse via the avail pool.
        let mut dropped = Vec::new();
        // Pending (cluster address, target refcount) assignments still to apply.
        let mut pending = vec![(address, refcount)];

        while let Some((addr, count)) = pending.pop() {
            let mut refcount_set = false;
            let mut new_cluster = None;

            while !refcount_set {
                match self.refcounts.set_cluster_refcount(
                    &mut self.raw_file,
                    addr,
                    count,
                    new_cluster.take(),
                ) {
                    Ok(None) => {
                        refcount_set = true;
                    }
                    Ok(Some(freed_cluster)) => {
                        // The old refblock cluster is no longer referenced by the refcount table.
                        // Mark it free (refcount 0) so it doesn't leak, and return it for reuse.
                        // Guard against scheduling the same cluster twice to guarantee termination.
                        if !dropped.contains(&freed_cluster) {
                            dropped.push(freed_cluster);
                            pending.push((freed_cluster, 0));
                        }
                        refcount_set = true;
                    }
                    Err(refcount::Error::EvictingRefCounts(e)) => {
                        return Err(e);
                    }
                    Err(refcount::Error::InvalidIndex) => {
                        return Err(std::io::Error::from_raw_os_error(EINVAL));
                    }
                    Err(refcount::Error::NeedCluster(need_addr)) => {
                        // Read the address and call set_cluster_refcount again.
                        new_cluster = Some((
                            need_addr,
                            VecCache::from_vec(self.raw_file.read_refcount_block(need_addr)?),
                        ));
                    }
                    Err(refcount::Error::NeedNewCluster) => {
                        // Allocate the cluster and call set_cluster_refcount again. The new
                        // refblock cluster must itself be reserved with a refcount of one.
                        let new_addr = self.get_new_cluster(None)?;
                        pending.push((new_addr, 1));
                        new_cluster = Some((
                            new_addr,
                            VecCache::new(self.refcounts.refcounts_per_block() as usize),
                        ));
                    }
                    Err(refcount::Error::ReadingRefCounts(e)) => {
                        return Err(e);
                    }
                }
            }
        }

        Ok(dropped)
    }

    fn sync_caches(&mut self) -> std::io::Result<()> {
        let mut meta_flushed = false;
        // Write out all dirty L2 tables.
        for (l1_index, l2_table) in self.l2_cache.iter_mut().filter(|(_k, v)| v.dirty()) {
            // The index must be valid from when we insterted it.
            let addr = self.l1_table[*l1_index];
            if addr != 0 {
                self.raw_file.write_pointer_table(
                    addr,
                    l2_table.get_values(),
                    CLUSTER_USED_FLAG,
                )?;
            } else {
                return Err(std::io::Error::from_raw_os_error(EINVAL));
            }
            l2_table.mark_clean();
            meta_flushed = true;
        }
        // Write the modified refcount blocks.
        meta_flushed |= self.refcounts.flush_blocks(&mut self.raw_file)?;
        // Fold meta_flushed into dirty_data before syncing so a transient sync error
        // is never skipped on a subsequent retry after caches were marked clean.
        if meta_flushed {
            self.dirty_data = true;
        }
        // Sync only when data or metadata changed; use fdatasync when file length did not grow
        // to avoid expensive full filesystem metadata checkpoints on Android UFS storage.
        if self.file_grew {
            self.raw_file.file_mut().sync_all()?;
        } else if self.dirty_data {
            self.raw_file.file_mut().sync_data()?;
        }
        self.dirty_data = false;
        self.file_grew = false;

        // Push L1 table and refcount table last as all the clusters they point to are now
        // guaranteed to be valid.
        let mut sync_required = false;
        if self.l1_table.dirty() {
            // L1 entries are held in memory masked to the L2 table offset (the `OFLAG_COPIED`
            // bit is stripped on read). Every L2 table crosvm allocates has a refcount of exactly
            // one and is never shared, so the qcow2 spec requires `OFLAG_COPIED` (bit 63) to be set
            // on each non-zero L1 entry. Re-OR `CLUSTER_USED_FLAG` here so we don't strip the flag
            // qemu set; otherwise `qemu-img check` reports "OFLAG_COPIED L2 cluster" for every
            // entry.
            // Tables that an internal snapshot shares are the exception.
            let mut values = self.l1_table.get_values().to_vec();
            if self.has_snapshots {
                for addr in values.iter_mut().filter(|addr| **addr != 0) {
                    if self.shared_refcount(*addr)? > 1 {
                        *addr |= SHARED_FLAG;
                    }
                }
            }
            self.raw_file.write_pointer_table(
                self.header.l1_table_offset,
                &values,
                CLUSTER_USED_FLAG,
            )?;
            self.l1_table.mark_clean();
            sync_required = true;
        }
        sync_required |= self.refcounts.flush_table(&mut self.raw_file)?;
        if sync_required {
            self.dirty_data = true;
            self.raw_file.file_mut().sync_data()?;
            self.dirty_data = false;
        }

        // The synced metadata no longer references the storage of freed compressed clusters, so
        // it is safe to reclaim now. punch_hole may be unsupported by the underlying FS; a
        // failure is non-fatal (the space is simply not reclaimed).
        let cluster_size = self.raw_file.cluster_size();
        for host in std::mem::take(&mut self.punch_clusters) {
            let _ = self.raw_file.file().punch_hole(host, cluster_size);
        }
        Ok(())
    }

    // Reads `count` bytes starting at `address`, calling `cb` repeatedly with the number of bytes
    // read so far, the number of bytes to read in that invocation, and the source of those bytes
    // (an uncompressed region of the raw file, the backing file, an in-memory decompressed cluster,
    // or a hole that reads back as zeroes).
    fn read_cb<F>(&mut self, address: u64, count: usize, mut cb: F) -> std::io::Result<usize>
    where
        F: FnMut(usize, usize, ReadSource) -> std::io::Result<()>,
    {
        let read_count: usize = self.limit_range_file(address, count);

        // Decode all of this request's compressed clusters up front and in parallel, so the copy
        // loop below serves them from the cache instead of decoding them one at a time.
        self.prefetch_compressed_clusters(address, count)?;

        let mut nread: usize = 0;
        while nread < read_count {
            let curr_addr = address + nread as u64;
            let count = self.limit_range_cluster(curr_addr, read_count - nread);

            match self.file_offset_read(curr_addr)? {
                ClusterData::Plain(offset) => {
                    cb(
                        nread,
                        count,
                        ReadSource::Disk {
                            file: self.raw_file.file_mut(),
                            offset,
                        },
                    )?;
                }
                ClusterData::Compressed(l2_entry) => {
                    let cluster_offset = self.raw_file.cluster_offset(curr_addr) as usize;
                    self.ensure_decompressed_cluster(l2_entry)?;
                    // Safe to unwrap: ensure_decompressed_cluster just moved this entry to the
                    // front of the cache.
                    let (_, data) = self.decompressed_clusters.front().unwrap();
                    cb(
                        nread,
                        count,
                        ReadSource::Memory(&data[cluster_offset..cluster_offset + count]),
                    )?;
                }
                ClusterData::Unallocated => {
                    if let Some(backing) = self.backing_file.as_mut() {
                        cb(
                            nread,
                            count,
                            ReadSource::Disk {
                                file: backing.as_mut(),
                                offset: curr_addr,
                            },
                        )?;
                    } else {
                        cb(nread, count, ReadSource::Zero)?;
                    }
                }
                ClusterData::Zero => {
                    cb(nread, count, ReadSource::Zero)?;
                }
            }

            nread += count;
        }
        Ok(read_count)
    }

    // Writes `count` bytes starting at `address`, calling `cb` repeatedly with the backing file,
    // number of bytes written so far, raw file offset, and number of bytes to write to the file in
    // that invocation. `cb_writes_data` promises that `cb` writes every byte it is asked to;
    // full-cluster writes can then skip copying the old cluster contents (backing file data or
    // decompressed data) into the newly allocated cluster. Callers whose `cb` writes nothing
    // (e.g. bare allocation) must pass false.
    fn write_cb<F>(
        &mut self,
        address: u64,
        count: usize,
        cb_writes_data: bool,
        mut cb: F,
    ) -> std::io::Result<usize>
    where
        F: FnMut(&mut File, usize, u64, usize) -> std::io::Result<()>,
    {
        let write_count: usize = self.limit_range_file(address, count);
        if write_count > 0 {
            self.dirty_data = true;
        }

        let mut nwritten: usize = 0;
        while nwritten < write_count {
            let curr_addr = address + nwritten as u64;
            let count = self.limit_range_cluster(curr_addr, write_count - nwritten);
            let overwrite_len = if cb_writes_data { count } else { 0 };
            let offset = self.file_offset_write(curr_addr, overwrite_len)?;

            cb(self.raw_file.file_mut(), nwritten, offset, count)?;

            nwritten += count;
        }
        Ok(write_count)
    }
}

impl Drop for QcowFile {
    fn drop(&mut self) {
        let _ = self.inner.get_mut().sync_caches();
    }
}

impl AsRawDescriptors for QcowFile {
    fn as_raw_descriptors(&self) -> Vec<RawDescriptor> {
        // Taking a lock here feels wrong, but this method is generally only used during
        // sandboxing, so it should be OK.
        let inner = self.inner.lock();
        let mut descriptors = vec![
            inner.raw_file.file().as_raw_descriptor(),
            self.io_file.as_raw_descriptor(),
        ];
        if let Some(backing) = &inner.backing_file {
            descriptors.append(&mut backing.as_raw_descriptors());
        }
        descriptors
    }
}

impl Read for QcowFile {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let inner = self.inner.get_mut();
        let len = buf.len();
        let slice = VolatileSlice::new(buf);
        let read_count =
            inner.read_cb(inner.current_offset, len, |already_read, count, source| {
                let sub_slice = slice.get_slice(already_read, count).unwrap();
                match source {
                    ReadSource::Disk { file, offset } => {
                        file.read_exact_at_volatile(sub_slice, offset)
                    }
                    ReadSource::Memory(bytes) => {
                        sub_slice.copy_from(bytes);
                        Ok(())
                    }
                    ReadSource::Zero => {
                        sub_slice.write_bytes(0);
                        Ok(())
                    }
                }
            })?;
        inner.current_offset += read_count as u64;
        Ok(read_count)
    }
}

impl Seek for QcowFile {
    fn seek(&mut self, pos: SeekFrom) -> std::io::Result<u64> {
        let inner = self.inner.get_mut();
        let new_offset: Option<u64> = match pos {
            SeekFrom::Start(off) => Some(off),
            SeekFrom::End(off) => {
                if off < 0 {
                    0i64.checked_sub(off)
                        .and_then(|increment| inner.virtual_size().checked_sub(increment as u64))
                } else {
                    inner.virtual_size().checked_add(off as u64)
                }
            }
            SeekFrom::Current(off) => {
                if off < 0 {
                    0i64.checked_sub(off)
                        .and_then(|increment| inner.current_offset.checked_sub(increment as u64))
                } else {
                    inner.current_offset.checked_add(off as u64)
                }
            }
        };

        if let Some(o) = new_offset {
            if o <= inner.virtual_size() {
                inner.current_offset = o;
                return Ok(o);
            }
        }
        Err(std::io::Error::from_raw_os_error(EINVAL))
    }
}

impl Write for QcowFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let inner = self.inner.get_mut();
        let write_count = inner.write_cb(
            inner.current_offset,
            buf.len(),
            true,
            |file, offset, raw_offset, count| {
                file.seek(SeekFrom::Start(raw_offset))?;
                file.write_all(&buf[offset..(offset + count)])
            },
        )?;
        inner.current_offset += write_count as u64;
        Ok(write_count)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.fsync()
    }
}

impl FileReadWriteAtVolatile for QcowFile {
    fn read_at_volatile(&self, slice: VolatileSlice, offset: u64) -> io::Result<usize> {
        let _io_guard = self.io_lock.read().unwrap();
        let (read_count, extents) = {
            let mut inner = self.inner.lock();
            if inner.backing_file.is_some() {
                return inner.read_cb(offset, slice.size(), |read, count, source| {
                    let sub_slice = slice.get_slice(read, count).unwrap();
                    match source {
                        ReadSource::Disk { file, offset } => {
                            file.read_exact_at_volatile(sub_slice, offset)
                        }
                        ReadSource::Memory(bytes) => {
                            sub_slice.copy_from(bytes);
                            Ok(())
                        }
                        ReadSource::Zero => {
                            sub_slice.write_bytes(0);
                            Ok(())
                        }
                    }
                });
            }

            let read_count = inner.limit_range_file(offset, slice.size());
            let mut extents: Vec<ReadExtent> = Vec::with_capacity(4);
            let mut nread: usize = 0;
            let mut has_compressed = false;
            while nread < read_count {
                let curr_addr = offset + nread as u64;
                let count = inner.limit_range_cluster(curr_addr, read_count - nread);
                match inner.file_offset_read(curr_addr)? {
                    ClusterData::Plain(host_off) => {
                        if let Some(ReadExtent::Disk {
                            host_off: prev_host,
                            len: prev_len,
                            ..
                        }) = extents.last_mut()
                        {
                            if *prev_host + *prev_len as u64 == host_off {
                                *prev_len += count;
                                nread += count;
                                continue;
                            }
                        }
                        extents.push(ReadExtent::Disk {
                            slice_off: nread,
                            host_off,
                            len: count,
                        });
                    }
                    ClusterData::Unallocated | ClusterData::Zero => {
                        if let Some(ReadExtent::Zero { len: prev_len, .. }) = extents.last_mut() {
                            *prev_len += count;
                            nread += count;
                            continue;
                        }
                        extents.push(ReadExtent::Zero {
                            slice_off: nread,
                            len: count,
                        });
                    }
                    ClusterData::Compressed(_) => {
                        has_compressed = true;
                        break;
                    }
                }
                nread += count;
            }

            if has_compressed {
                return inner.read_cb(offset, slice.size(), |read, count, source| {
                    let sub_slice = slice.get_slice(read, count).unwrap();
                    match source {
                        ReadSource::Disk { file, offset } => {
                            file.read_exact_at_volatile(sub_slice, offset)
                        }
                        ReadSource::Memory(bytes) => {
                            sub_slice.copy_from(bytes);
                            Ok(())
                        }
                        ReadSource::Zero => {
                            sub_slice.write_bytes(0);
                            Ok(())
                        }
                    }
                });
            }

            (read_count, extents)
        };

        // Mutex is released: issue coalesced pread() calls concurrently across worker threads.
        for extent in extents {
            match extent {
                ReadExtent::Disk {
                    slice_off,
                    host_off,
                    len,
                } => {
                    let sub_slice = slice.get_slice(slice_off, len).unwrap();
                    self.io_file.read_exact_at_volatile(sub_slice, host_off)?;
                }
                ReadExtent::Zero { slice_off, len } => {
                    let sub_slice = slice.get_slice(slice_off, len).unwrap();
                    sub_slice.write_bytes(0);
                }
            }
        }
        Ok(read_count)
    }

    fn write_at_volatile(&self, slice: VolatileSlice, offset: u64) -> io::Result<usize> {
        let _io_guard = self.io_lock.write().unwrap();
        let mut inner = self.inner.lock();
        inner.write_cb(
            offset,
            slice.size(),
            true,
            |file, offset, raw_offset, count| {
                let sub_slice = slice.get_slice(offset, count).unwrap();
                file.write_all_at_volatile(sub_slice, raw_offset)
            },
        )
    }
}

impl FileSync for QcowFile {
    fn fsync(&self) -> std::io::Result<()> {
        let _io_guard = self.io_lock.write().unwrap();
        let mut inner = self.inner.lock();
        inner.sync_caches()?;
        let unref_clusters = std::mem::take(&mut inner.unref_clusters);
        inner.avail_clusters.extend(unref_clusters);
        Ok(())
    }

    fn fdatasync(&self) -> io::Result<()> {
        // QcowFile does not implement fdatasync. Just fall back to fsync.
        self.fsync()
    }
}

impl FileSetLen for QcowFile {
    fn set_len(&self, _len: u64) -> std::io::Result<()> {
        Err(std::io::Error::new(
            std::io::ErrorKind::Other,
            "set_len() not supported for QcowFile",
        ))
    }
}

impl DiskGetLen for QcowFile {
    fn get_len(&self) -> io::Result<u64> {
        Ok(self.virtual_size)
    }
}

impl FileAllocate for QcowFile {
    fn allocate(&self, offset: u64, len: u64) -> io::Result<()> {
        let _io_guard = self.io_lock.write().unwrap();
        let mut inner = self.inner.lock();
        // Call write_cb with a do-nothing callback, which will have the effect
        // of allocating all clusters in the specified range. The callback writes no data, so it
        // must not promise `cb_writes_data`: existing contents (backing file or compressed data)
        // still have to be copied into any newly allocated cluster.
        inner.write_cb(
            offset,
            len as usize,
            false,
            |_file, _offset, _raw_offset, _count| Ok(()),
        )?;
        Ok(())
    }
}

impl PunchHole for QcowFile {
    fn punch_hole(&self, offset: u64, length: u64) -> std::io::Result<()> {
        let _io_guard = self.io_lock.write().unwrap();
        let mut inner = self.inner.lock();
        let mut remaining = length;
        let mut offset = offset;
        while remaining > 0 {
            let chunk_length = min(remaining, usize::MAX as u64) as usize;
            inner.zero_bytes(offset, chunk_length)?;
            remaining -= chunk_length as u64;
            offset += chunk_length as u64;
        }
        Ok(())
    }
}

impl WriteZeroesAt for QcowFile {
    fn write_zeroes_at(&self, offset: u64, length: usize) -> io::Result<usize> {
        self.punch_hole(offset, length as u64)?;
        Ok(length)
    }
}

impl ToAsyncDisk for QcowFile {
    fn to_async_disk(self: Box<Self>, ex: &Executor) -> crate::Result<Box<dyn AsyncDisk>> {
        Ok(Box::new(AsyncDiskFileWrapper::new(*self, ex)))
    }
}

// Returns an Error if the given offset doesn't align to a cluster boundary.
fn offset_is_cluster_boundary(offset: u64, cluster_bits: u32) -> Result<()> {
    if offset & ((0x01 << cluster_bits) - 1) != 0 {
        return Err(Error::InvalidOffset(offset));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use crate::zstd_ffi as zstd;
    use std::fs::OpenOptions;
    use std::io::Read;
    use std::io::Seek;
    use std::io::SeekFrom;
    use std::io::Write;

    use tempfile::tempfile;
    use tempfile::TempDir;

    use super::*;

    #[test]
    fn decompress_zstd_cluster_full_frame_with_sector_padding() {
        let cluster: Vec<u8> = (0..4096u32).map(|i| (i % 251) as u8).collect();
        let mut compressed = zstd::stream::encode_all(cluster.as_slice(), 3).unwrap();
        // qcow2 stores compressed clusters at 512-byte sector granularity; the tail past the
        // frame is arbitrary junk that the decoder must never parse.
        compressed.resize(compressed.len().next_multiple_of(512), 0xa5);
        let mut out = vec![0u8; 4096];
        decompress_zstd_cluster(&compressed, &mut out).unwrap();
        assert_eq!(out, cluster);
    }

    #[test]
    fn decompress_zstd_cluster_short_frame_stops_at_frame_end() {
        // A frame shorter than the cluster must be followed by zeros and must not try to
        // parse the junk padding after the frame as a second zstd frame.
        let data = vec![0x5au8; 1000];
        let mut compressed = zstd::stream::encode_all(data.as_slice(), 3).unwrap();
        compressed.resize(compressed.len().next_multiple_of(512), 0xa5);
        let mut out = vec![0xffu8; 4096];
        decompress_zstd_cluster(&compressed, &mut out).unwrap();
        assert_eq!(&out[..1000], data.as_slice());
        assert!(out[1000..].iter().all(|&b| b == 0));
    }

    #[test]
    fn decompress_clusters_parallel_matches_serial() {
        // Many distinct clusters so the batch is split across several worker threads; each L2 key
        // is arbitrary here (the decoder only uses it as the returned tag).
        let cluster_size = 4096usize;
        let clusters: Vec<(u64, Vec<u8>)> = (0..37u64)
            .map(|i| {
                let content: Vec<u8> = (0..cluster_size)
                    .map(|b| ((b as u64).wrapping_mul(i + 1) % 253) as u8)
                    .collect();
                (i * 0x1000, content)
            })
            .collect();

        let jobs: Vec<(u64, Vec<u8>)> = clusters
            .iter()
            .map(|(l2, content)| (*l2, zstd::stream::encode_all(content.as_slice(), 3).unwrap()))
            .collect();

        let mut decoded =
            decompress_clusters_parallel(QCOW_COMPRESSION_TYPE_ZSTD, cluster_size, jobs).unwrap();
        // The returned order is unspecified, so sort by key before comparing.
        decoded.sort_by_key(|(l2, _)| *l2);

        assert_eq!(decoded.len(), clusters.len());
        for ((got_l2, got), (want_l2, want)) in decoded.iter().zip(clusters.iter()) {
            assert_eq!(got_l2, want_l2);
            assert_eq!(got, want);
        }
    }

    #[test]
    fn decompress_clusters_parallel_single_and_empty() {
        let cluster_size = 4096usize;
        // Zero jobs -> empty result (no thread spawned).
        assert!(decompress_clusters_parallel(QCOW_COMPRESSION_TYPE_ZSTD, cluster_size, vec![])
            .unwrap()
            .is_empty());

        // One job -> inline decode, correct content.
        let content: Vec<u8> = (0..cluster_size).map(|b| (b % 250) as u8).collect();
        let compressed = zstd::stream::encode_all(content.as_slice(), 3).unwrap();
        let decoded =
            decompress_clusters_parallel(QCOW_COMPRESSION_TYPE_ZSTD, cluster_size, vec![(9, compressed)])
                .unwrap();
        assert_eq!(decoded, vec![(9, content)]);
    }

    fn valid_header() -> Vec<u8> {
        vec![
            0x51u8, 0x46, 0x49, 0xfb, // magic
            0x00, 0x00, 0x00, 0x03, // version
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // backing file offset
            0x00, 0x00, 0x00, 0x00, // backing file size
            0x00, 0x00, 0x00, 0x10, // cluster_bits
            0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, // size
            0x00, 0x00, 0x00, 0x00, // crypt method
            0x00, 0x00, 0x01, 0x00, // L1 size
            0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, // L1 table offset
            0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, // refcount table offset
            0x00, 0x00, 0x00, 0x03, // refcount table clusters
            0x00, 0x00, 0x00, 0x00, // nb snapshots
            0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, // snapshots offset
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // incompatible_features
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // compatible_features
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // autoclear_features
            0x00, 0x00, 0x00, 0x04, // refcount_order
            0x00, 0x00, 0x00, 0x68, // header_length
        ]
    }

    // Test case found by clusterfuzz to allocate excessive memory.
    fn test_huge_header() -> Vec<u8> {
        vec![
            0x51, 0x46, 0x49, 0xfb, // magic
            0x00, 0x00, 0x00, 0x03, // version
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // backing file offset
            0x00, 0x00, 0x00, 0x00, // backing file size
            0x00, 0x00, 0x00, 0x09, // cluster_bits
            0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, // size
            0x00, 0x00, 0x00, 0x00, // crypt method
            0x00, 0x00, 0x01, 0x00, // L1 size
            0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, // L1 table offset
            0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, // refcount table offset
            0x00, 0x00, 0x00, 0x03, // refcount table clusters
            0x00, 0x00, 0x00, 0x00, // nb snapshots
            0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, // snapshots offset
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // incompatible_features
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // compatible_features
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // autoclear_features
            0x00, 0x00, 0x00, 0x04, // refcount_order
            0x00, 0x00, 0x00, 0x68, // header_length
        ]
    }

    fn test_params() -> DiskFileParams {
        DiskFileParams {
            path: PathBuf::from("/foo"),
            is_read_only: false,
            is_sparse_file: false,
            is_overlapped: false,
            is_direct: false,
            lock: true,
            depth: 0,
        }
    }

    fn basic_file(header: &[u8]) -> File {
        let mut disk_file = tempfile().expect("failed to create temp file");
        disk_file.write_all(header).unwrap();
        disk_file.set_len(0x8000_0000).unwrap();
        disk_file.seek(SeekFrom::Start(0)).unwrap();
        disk_file
    }

    fn with_basic_file<F>(header: &[u8], mut testfn: F)
    where
        F: FnMut(File),
    {
        testfn(basic_file(header)); // File closed when the function exits.
    }

    fn with_default_file<F>(file_size: u64, mut testfn: F)
    where
        F: FnMut(QcowFile),
    {
        let file = tempfile().expect("failed to create temp file");
        let qcow_file = QcowFile::new(file, test_params(), file_size).unwrap();

        testfn(qcow_file); // File closed when the function exits.
    }

    // Test helper function to convert a normal slice to a VolatileSlice and write it.
    fn write_all_at(qcow: &mut QcowFile, data: &[u8], offset: u64) -> std::io::Result<()> {
        let mut mem = data.to_owned();
        let vslice = VolatileSlice::new(&mut mem);
        qcow.write_all_at_volatile(vslice, offset)
    }

    // Test helper function to read to a VolatileSlice and copy it to a normal slice.
    fn read_exact_at(qcow: &mut QcowFile, data: &mut [u8], offset: u64) -> std::io::Result<()> {
        let mut mem = data.to_owned();
        let vslice = VolatileSlice::new(&mut mem);
        qcow.read_exact_at_volatile(vslice, offset)?;
        vslice.copy_to(data);
        Ok(())
    }

    #[test]
    fn default_header() {
        let header = QcowHeader::create_for_size_and_path(0x10_0000, None);
        let mut disk_file = tempfile().expect("failed to create temp file");
        header
            .expect("Failed to create header.")
            .write_to(&mut disk_file)
            .expect("Failed to write header to shm.");
        disk_file.seek(SeekFrom::Start(0)).unwrap();
        QcowFile::from(disk_file, test_params())
            .expect("Failed to create Qcow from default Header");
    }

    // Writes a valid default image whose header has `incompatible_features` forced to `features`,
    // then tries to open it, returning the result.
    fn open_with_incompatible_features(features: u64) -> Result<QcowFile> {
        let mut header = QcowHeader::create_for_size_and_path(0x10_0000, None)
            .expect("Failed to create header.");
        header.incompatible_features = features;
        let mut disk_file = tempfile().expect("failed to create temp file");
        header
            .write_to(&mut disk_file)
            .expect("Failed to write header.");
        disk_file.seek(SeekFrom::Start(0)).unwrap();
        QcowFile::from(disk_file, test_params())
    }

    #[test]
    fn rejects_unsupported_incompatible_feature() {
        // Bit 4 (extended L2 entries) is a layout crosvm cannot parse; opening must fail rather
        // than silently misread the 128-bit L2 entries as 64-bit pointers.
        let extended_l2 = 1 << 4;
        match open_with_incompatible_features(extended_l2) {
            Err(Error::UnsupportedIncompatibleFeatures(bits)) => assert_eq!(bits, extended_l2),
            other => panic!("expected UnsupportedIncompatibleFeatures, got {other:?}"),
        }
    }

    #[test]
    fn rejects_compression_feature_mismatch() {
        // The compression incompatible bit (3) is set but the compression type is the default
        // (zlib); qemu only sets the bit for a non-default type, so this header is malformed.
        match open_with_incompatible_features(INCOMPATIBLE_FEATURES_COMPRESSION) {
            Err(Error::UnsupportedCompressionFeatureMismatch { .. }) => {}
            other => panic!("expected UnsupportedCompressionFeatureMismatch, got {other:?}"),
        }
    }

    #[test]
    fn tolerates_dirty_incompatible_feature() {
        // The dirty bit is tolerated: crosvm rebuilds the refcounts on open, so the image is safe
        // to use even though an interrupted write may have left the refcounts stale.
        open_with_incompatible_features(INCOMPATIBLE_FEATURES_DIRTY)
            .expect("dirty image should open after a refcount rebuild");
    }

    #[test]
    fn header_read() {
        with_basic_file(&valid_header(), |mut disk_file: File| {
            QcowHeader::new(&mut disk_file).expect("Failed to create Header.");
        });
    }

    #[test]
    fn header_with_backing() {
        let header = QcowHeader::create_for_size_and_path(0x10_0000, Some("/my/path/to/a/file"))
            .expect("Failed to create header.");
        let mut disk_file = tempfile().expect("failed to create temp file");
        header
            .write_to(&mut disk_file)
            .expect("Failed to write header to shm.");
        disk_file.seek(SeekFrom::Start(0)).unwrap();
        let read_header = QcowHeader::new(&mut disk_file).expect("Failed to create header.");
        assert_eq!(
            header.backing_file_path,
            Some(String::from("/my/path/to/a/file"))
        );
        assert_eq!(read_header.backing_file_path, header.backing_file_path);
    }

    #[test]
    fn invalid_magic() {
        let invalid_header = vec![0x51u8, 0x46, 0x4a, 0xfb];
        with_basic_file(&invalid_header, |mut disk_file: File| {
            QcowHeader::new(&mut disk_file).expect_err("Invalid header worked.");
        });
    }

    #[test]
    fn invalid_refcount_order() {
        let mut header = valid_header();
        header[99] = 2;
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Invalid refcount order worked.");
        });
    }

    #[test]
    fn snapshots_rejected_when_refcounts_need_a_rebuild() {
        let mut header = valid_header();
        header[63] = 1; // nb_snapshots
        with_basic_file(&header, |disk_file: File| {
            // The refcounts of this one are all zero.
            QcowFile::from(disk_file, test_params())
                .expect_err("Refcounts were rebuilt without looking at the snapshots.");
        });
    }

    fn qemu_img(args: &[&str]) -> Option<String> {
        let output = std::process::Command::new("qemu-img")
            .args(args)
            .output()
            .ok()?;
        assert!(
            output.status.success(),
            "qemu-img {args:?}: {}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        Some(String::from_utf8_lossy(&output.stdout).into_owned())
    }

    // Writes to images whose clusters internal snapshots share, against a model of the contents.
    // qemu-img makes, restores and deletes the snapshots and judges the result.
    // With `killed` the image is not closed, as when a VM is ended at once: what was written since
    // the last flush may be lost, but nothing else.
    fn write_beside_snapshots(
        options: &str,
        size: usize,
        compressed: bool,
        backing: bool,
        killed: bool,
    ) {
        if qemu_img(&["--version"]).is_none() {
            eprintln!("qemu-img is not here: writing beside snapshots was not tested");
            return;
        }
        let dir = tempfile::TempDir::new().unwrap();
        let path = |name: &str| dir.path().join(name).to_str().unwrap().to_owned();
        let (image, raw, out) = (path("image.qcow2"), path("raw"), path("out"));
        let mut state = 0x2545_f491_4f6c_dd1du64;
        let mut random = move |below: usize| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as usize % below
        };
        let mut model: Vec<u8> = (0..size)
            .map(|i| if (i >> 17) % 3 == 0 { 0 } else { (i >> 9) as u8 })
            .collect();
        std::fs::write(&raw, &model).unwrap();
        if backing {
            qemu_img(&[
                "create", "-q", "-f", "qcow2", "-F", "raw", "-b", &raw, "-o", options, &image,
            ]);
        } else {
            let mut args = vec!["convert", "-f", "raw", "-O", "qcow2", "-o", options];
            if compressed {
                args.push("-c");
            }
            args.extend([raw.as_str(), image.as_str()]);
            qemu_img(&args);
        }
        let open = || {
            let file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(&image)
                .unwrap();
            QcowFile::from(file, test_params()).unwrap()
        };
        let check = |snapshots: &[(String, Vec<u8>)], model: &[u8]| {
            let result = std::process::Command::new("qemu-img")
                .args(["check", "-f", "qcow2", &image])
                .output()
                .unwrap();
            // 3: no errors, but leaked clusters.
            let code = result.status.code();
            assert!(
                code == Some(0) || killed && code == Some(3),
                "{}",
                String::from_utf8_lossy(&result.stderr)
            );
            qemu_img(&["convert", "-f", "qcow2", "-O", "raw", &image, &out]);
            assert!(std::fs::read(&out).unwrap() == model, "contents");
            for (name, contents) in snapshots {
                qemu_img(&[
                    "convert", "-f", "qcow2", "-O", "raw", "-l", name, &image, &out,
                ]);
                assert!(
                    &std::fs::read(&out).unwrap() == contents,
                    "snapshot {name} changed"
                );
            }
        };
        let mut snapshots: Vec<(String, Vec<u8>)> = Vec::new();
        for round in 0..9 {
            match round {
                0..=2 | 6 => {
                    let name = format!("s{round}");
                    qemu_img(&["snapshot", "-c", &name, &image]);
                    snapshots.push((name, model.clone()));
                }
                3 | 7 => {
                    let (name, contents) = &snapshots[random(snapshots.len())];
                    qemu_img(&["snapshot", "-a", name, &image]);
                    model.clone_from(contents);
                }
                4 | 8 => {
                    let (name, _) = snapshots.remove(random(snapshots.len()));
                    qemu_img(&["snapshot", "-d", &name, &image]);
                }
                _ => {}
            }
            let mut qcow = open();
            for step in 0..120 {
                let from = random(size - 1);
                let most = 1 << (1 + random(18));
                let len = 1 + random((size - from).min(most));
                match random(6) {
                    0 => {
                        qcow.punch_hole(from as u64, len as u64).unwrap();
                        model[from..from + len].fill(0);
                    }
                    1 => {
                        qcow.write_zeroes_all_at(from as u64, len).unwrap();
                        model[from..from + len].fill(0);
                    }
                    _ => {
                        let data: Vec<u8> = (0..len).map(|i| (i + step * 7 + round) as u8).collect();
                        write_all_at(&mut qcow, &data, from as u64).unwrap();
                        model[from..from + len].copy_from_slice(&data);
                    }
                }
                if random(20) == 0 {
                    qcow.fsync().unwrap();
                }
                if random(10) == 0 {
                    let from = random(size - 1);
                    let mut data = vec![0u8; 1 + random((size - from).min(300_000))];
                    read_exact_at(&mut qcow, &mut data, from as u64).unwrap();
                    assert!(data == model[from..from + data.len()], "reading back");
                }
            }
            if killed {
                std::mem::forget(qcow);
                qemu_img(&["convert", "-f", "qcow2", "-O", "raw", &image, &out]);
                model = std::fs::read(&out).unwrap();
            } else {
                drop(qcow);
            }
            check(&snapshots, &model);
        }
    }

    #[test]
    fn writes_beside_snapshots() {
        write_beside_snapshots("cluster_size=64k", 5 << 20, false, false, false);
    }

    #[test]
    fn writes_beside_snapshots_many_l2_tables() {
        // An L2 table of 128 entries covers 128 KiB: far more tables than the cache holds.
        write_beside_snapshots("cluster_size=1k", 12 << 20, false, false, false);
        write_beside_snapshots("cluster_size=4k", 40 << 20, false, false, false);
    }

    #[test]
    fn snapshots_rejected_when_the_refcount_table_is_small() {
        let dir = tempfile::TempDir::new().unwrap();
        let image = dir.path().join("image.qcow2");
        let name = image.to_str().unwrap();
        // One cluster of the table is for 8 MiB of the file.
        if qemu_img(&["--version"]).is_none() {
            return;
        }
        qemu_img(&["create", "-q", "-f", "qcow2", "-o", "cluster_size=512", name, "9M"]);
        qemu_img(&["snapshot", "-c", "one", name]);
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&image)
            .unwrap();
        assert!(matches!(
            QcowFile::from(file, test_params()),
            Err(Error::SnapshotsNeedRefcounts)
        ));
    }

    #[test]
    fn writes_beside_snapshots_compressed() {
        write_beside_snapshots("cluster_size=64k", 5 << 20, true, false, false);
        write_beside_snapshots("cluster_size=4k,compression_type=zstd", 5 << 20, true, false, false);
    }

    #[test]
    fn writes_beside_snapshots_killed() {
        write_beside_snapshots("cluster_size=64k", 5 << 20, false, false, true);
        write_beside_snapshots("cluster_size=1k", 5 << 20, true, false, true);
        write_beside_snapshots("cluster_size=4k", 5 << 20, false, true, true);
    }

    #[test]
    fn writes_beside_snapshots_with_backing() {
        write_beside_snapshots("cluster_size=64k", 5 << 20, false, true, false);
    }

    #[test]
    fn snapshots_allowed_when_read_only() {
        let mut header = valid_header();
        header[63] = 1; // nb_snapshots
        with_basic_file(&header, |disk_file: File| {
            let params = DiskFileParams {
                is_read_only: true,
                ..test_params()
            };
            QcowFile::from(disk_file, params)
                .expect("Read-only image with internal snapshots rejected.");
        });
    }

    #[test]
    fn invalid_cluster_bits() {
        let mut header = valid_header();
        header[23] = 3;
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Failed to create file.");
        });
    }

    #[test]
    fn test_header_huge_file() {
        let header = test_huge_header();
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Failed to create file.");
        });
    }

    #[test]
    fn test_header_excessive_file_size_rejected() {
        let mut header = valid_header();
        header[24..32].copy_from_slice(&[0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x1e]);
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Failed to create file.");
        });
    }

    #[test]
    fn test_huge_l1_table() {
        let mut header = valid_header();
        header[36] = 0x12;
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Failed to create file.");
        });
    }

    #[test]
    fn test_header_1_tb_file_min_cluster() {
        let mut header = test_huge_header();
        header[24] = 0;
        header[26] = 1;
        header[31] = 0;
        // 1 TB with the min cluster size makes the arrays too big, it should fail.
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params()).expect_err("Failed to create file.");
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn test_header_1_tb_file() {
        let mut header = test_huge_header();
        // reset to 1 TB size.
        header[24] = 0;
        header[26] = 1;
        header[31] = 0;
        // set cluster_bits
        header[23] = 16;
        with_basic_file(&header, |disk_file: File| {
            let mut qcow =
                QcowFile::from(disk_file, test_params()).expect("Failed to create file.");
            let value = 0x0000_0040_3f00_ffffu64;
            write_all_at(&mut qcow, &value.to_le_bytes(), 0x100_0000_0000 - 8)
                .expect("failed to write data");
        });
    }

    #[test]
    fn test_header_huge_num_refcounts() {
        let mut header = valid_header();
        header[56..60].copy_from_slice(&[0x02, 0x00, 0xe8, 0xff]);
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params())
                .expect_err("Created disk with excessive refcount clusters");
        });
    }

    #[test]
    fn test_header_huge_refcount_offset() {
        let mut header = valid_header();
        header[48..56].copy_from_slice(&[0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x02, 0x00]);
        with_basic_file(&header, |disk_file: File| {
            QcowFile::from(disk_file, test_params())
                .expect_err("Created disk with excessive refcount offset");
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_read_start() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            write_all_at(&mut q, b"test first bytes", 0).expect("Failed to write test string.");
            let mut buf = [0u8; 4];
            read_exact_at(&mut q, &mut buf, 0).expect("Failed to read.");
            assert_eq!(&buf, b"test");
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_read_start_backing() {
        let disk_file = basic_file(&valid_header());
        let mut backing = QcowFile::from(disk_file, test_params()).unwrap();
        write_all_at(&mut backing, b"test first bytes", 0).expect("Failed to write test string.");
        let mut buf = [0u8; 4];
        let wrapping_disk_file = basic_file(&valid_header());
        let mut wrapping = QcowFile::from(wrapping_disk_file, test_params()).unwrap();
        wrapping.set_backing_file(Some(Box::new(backing)));
        read_exact_at(&mut wrapping, &mut buf, 0).expect("Failed to read.");
        assert_eq!(&buf, b"test");
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_read_start_backing_overlap() {
        let disk_file = basic_file(&valid_header());
        let mut backing = QcowFile::from(disk_file, test_params()).unwrap();
        write_all_at(&mut backing, b"test first bytes", 0).expect("Failed to write test string.");
        let wrapping_disk_file = basic_file(&valid_header());
        let mut wrapping = QcowFile::from(wrapping_disk_file, test_params()).unwrap();
        wrapping.set_backing_file(Some(Box::new(backing)));
        write_all_at(&mut wrapping, b"TEST", 0).expect("Failed to write second test string.");
        let mut buf = [0u8; 10];
        read_exact_at(&mut wrapping, &mut buf, 0).expect("Failed to read.");
        assert_eq!(&buf, b"TEST first");
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn offset_write_read() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            let b = [0x55u8; 0x1000];
            write_all_at(&mut q, &b, 0xfff2000).expect("Failed to write test string.");
            let mut buf = [0u8; 4];
            read_exact_at(&mut q, &mut buf, 0xfff2000).expect("Failed to read.");
            assert_eq!(buf[0], 0x55);
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_zeroes_read() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            // Write some test data.
            let b = [0x55u8; 0x1000];
            write_all_at(&mut q, &b, 0xfff2000).expect("Failed to write test string.");
            // Overwrite the test data with zeroes.
            q.write_zeroes_all_at(0xfff2000, 0x200)
                .expect("Failed to write zeroes.");
            // Verify that the correct part of the data was zeroed out.
            let mut buf = [0u8; 0x1000];
            read_exact_at(&mut q, &mut buf, 0xfff2000).expect("Failed to read.");
            assert_eq!(buf[0], 0);
            assert_eq!(buf[0x1FF], 0);
            assert_eq!(buf[0x200], 0x55);
            assert_eq!(buf[0xFFF], 0x55);
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_zeroes_full_cluster() {
        // Choose a size that is larger than a cluster.
        // valid_header uses cluster_bits = 12, which corresponds to a cluster size of 4096.
        const CHUNK_SIZE: usize = 4096 * 2 + 512;
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            // Write some test data.
            let b = [0x55u8; CHUNK_SIZE];
            write_all_at(&mut q, &b, 0).expect("Failed to write test string.");
            // Overwrite the full cluster with zeroes.
            q.write_zeroes_all_at(0, CHUNK_SIZE)
                .expect("Failed to write zeroes.");
            // Verify that the data was zeroed out.
            let mut buf = [0u8; CHUNK_SIZE];
            read_exact_at(&mut q, &mut buf, 0).expect("Failed to read.");
            assert_eq!(buf[0], 0);
            assert_eq!(buf[CHUNK_SIZE - 1], 0);
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn write_zeroes_backing() {
        let disk_file = basic_file(&valid_header());
        let mut backing = QcowFile::from(disk_file, test_params()).unwrap();
        // Write some test data.
        let b = [0x55u8; 0x1000];
        write_all_at(&mut backing, &b, 0xfff2000).expect("Failed to write test string.");
        let wrapping_disk_file = basic_file(&valid_header());
        let mut wrapping = QcowFile::from(wrapping_disk_file, test_params()).unwrap();
        wrapping.set_backing_file(Some(Box::new(backing)));
        // Overwrite the test data with zeroes.
        // This should allocate new clusters in the wrapping file so that they can be zeroed.
        wrapping
            .write_zeroes_all_at(0xfff2000, 0x200)
            .expect("Failed to write zeroes.");
        // Verify that the correct part of the data was zeroed out.
        let mut buf = [0u8; 0x1000];
        read_exact_at(&mut wrapping, &mut buf, 0xfff2000).expect("Failed to read.");
        assert_eq!(buf[0], 0);
        assert_eq!(buf[0x1FF], 0);
        assert_eq!(buf[0x200], 0x55);
        assert_eq!(buf[0xFFF], 0x55);
    }
    #[test]
    fn test_header() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            assert_eq!(q.inner.get_mut().virtual_size(), 0x20_0000_0000);
        });
    }

    #[test]
    fn read_small_buffer() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            let mut b = [5u8; 16];
            read_exact_at(&mut q, &mut b, 1000).expect("Failed to read.");
            assert_eq!(0, b[0]);
            assert_eq!(0, b[15]);
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn replay_ext4() {
        with_basic_file(&valid_header(), |disk_file: File| {
            let mut q = QcowFile::from(disk_file, test_params()).unwrap();
            const BUF_SIZE: usize = 0x1000;
            let mut b = [0u8; BUF_SIZE];

            struct Transfer {
                pub write: bool,
                pub addr: u64,
            }

            // Write transactions from mkfs.ext4.
            let xfers: Vec<Transfer> = vec![
                Transfer {
                    write: false,
                    addr: 0xfff0000,
                },
                Transfer {
                    write: false,
                    addr: 0xfffe000,
                },
                Transfer {
                    write: false,
                    addr: 0x0,
                },
                Transfer {
                    write: false,
                    addr: 0x1000,
                },
                Transfer {
                    write: false,
                    addr: 0xffff000,
                },
                Transfer {
                    write: false,
                    addr: 0xffdf000,
                },
                Transfer {
                    write: false,
                    addr: 0xfff8000,
                },
                Transfer {
                    write: false,
                    addr: 0xffe0000,
                },
                Transfer {
                    write: false,
                    addr: 0xffce000,
                },
                Transfer {
                    write: false,
                    addr: 0xffb6000,
                },
                Transfer {
                    write: false,
                    addr: 0xffab000,
                },
                Transfer {
                    write: false,
                    addr: 0xffa4000,
                },
                Transfer {
                    write: false,
                    addr: 0xff8e000,
                },
                Transfer {
                    write: false,
                    addr: 0xff86000,
                },
                Transfer {
                    write: false,
                    addr: 0xff84000,
                },
                Transfer {
                    write: false,
                    addr: 0xff89000,
                },
                Transfer {
                    write: false,
                    addr: 0xfe7e000,
                },
                Transfer {
                    write: false,
                    addr: 0x100000,
                },
                Transfer {
                    write: false,
                    addr: 0x3000,
                },
                Transfer {
                    write: false,
                    addr: 0x7000,
                },
                Transfer {
                    write: false,
                    addr: 0xf000,
                },
                Transfer {
                    write: false,
                    addr: 0x2000,
                },
                Transfer {
                    write: false,
                    addr: 0x4000,
                },
                Transfer {
                    write: false,
                    addr: 0x5000,
                },
                Transfer {
                    write: false,
                    addr: 0x6000,
                },
                Transfer {
                    write: false,
                    addr: 0x8000,
                },
                Transfer {
                    write: false,
                    addr: 0x9000,
                },
                Transfer {
                    write: false,
                    addr: 0xa000,
                },
                Transfer {
                    write: false,
                    addr: 0xb000,
                },
                Transfer {
                    write: false,
                    addr: 0xc000,
                },
                Transfer {
                    write: false,
                    addr: 0xd000,
                },
                Transfer {
                    write: false,
                    addr: 0xe000,
                },
                Transfer {
                    write: false,
                    addr: 0x10000,
                },
                Transfer {
                    write: false,
                    addr: 0x11000,
                },
                Transfer {
                    write: false,
                    addr: 0x12000,
                },
                Transfer {
                    write: false,
                    addr: 0x13000,
                },
                Transfer {
                    write: false,
                    addr: 0x14000,
                },
                Transfer {
                    write: false,
                    addr: 0x15000,
                },
                Transfer {
                    write: false,
                    addr: 0x16000,
                },
                Transfer {
                    write: false,
                    addr: 0x17000,
                },
                Transfer {
                    write: false,
                    addr: 0x18000,
                },
                Transfer {
                    write: false,
                    addr: 0x19000,
                },
                Transfer {
                    write: false,
                    addr: 0x1a000,
                },
                Transfer {
                    write: false,
                    addr: 0x1b000,
                },
                Transfer {
                    write: false,
                    addr: 0x1c000,
                },
                Transfer {
                    write: false,
                    addr: 0x1d000,
                },
                Transfer {
                    write: false,
                    addr: 0x1e000,
                },
                Transfer {
                    write: false,
                    addr: 0x1f000,
                },
                Transfer {
                    write: false,
                    addr: 0x21000,
                },
                Transfer {
                    write: false,
                    addr: 0x22000,
                },
                Transfer {
                    write: false,
                    addr: 0x24000,
                },
                Transfer {
                    write: false,
                    addr: 0x40000,
                },
                Transfer {
                    write: false,
                    addr: 0x0,
                },
                Transfer {
                    write: false,
                    addr: 0x3000,
                },
                Transfer {
                    write: false,
                    addr: 0x7000,
                },
                Transfer {
                    write: false,
                    addr: 0x0,
                },
                Transfer {
                    write: false,
                    addr: 0x1000,
                },
                Transfer {
                    write: false,
                    addr: 0x2000,
                },
                Transfer {
                    write: false,
                    addr: 0x3000,
                },
                Transfer {
                    write: false,
                    addr: 0x0,
                },
                Transfer {
                    write: false,
                    addr: 0x449000,
                },
                Transfer {
                    write: false,
                    addr: 0x48000,
                },
                Transfer {
                    write: false,
                    addr: 0x48000,
                },
                Transfer {
                    write: false,
                    addr: 0x448000,
                },
                Transfer {
                    write: false,
                    addr: 0x44a000,
                },
                Transfer {
                    write: false,
                    addr: 0x48000,
                },
                Transfer {
                    write: false,
                    addr: 0x48000,
                },
                Transfer {
                    write: true,
                    addr: 0x0,
                },
                Transfer {
                    write: true,
                    addr: 0x448000,
                },
                Transfer {
                    write: true,
                    addr: 0x449000,
                },
                Transfer {
                    write: true,
                    addr: 0x44a000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff0000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff1000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff2000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff3000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff4000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff5000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff6000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff7000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff8000,
                },
                Transfer {
                    write: true,
                    addr: 0xfff9000,
                },
                Transfer {
                    write: true,
                    addr: 0xfffa000,
                },
                Transfer {
                    write: true,
                    addr: 0xfffb000,
                },
                Transfer {
                    write: true,
                    addr: 0xfffc000,
                },
                Transfer {
                    write: true,
                    addr: 0xfffd000,
                },
                Transfer {
                    write: true,
                    addr: 0xfffe000,
                },
                Transfer {
                    write: true,
                    addr: 0xffff000,
                },
            ];

            for xfer in &xfers {
                if xfer.write {
                    write_all_at(&mut q, &b, xfer.addr).expect("Failed to write.");
                } else {
                    read_exact_at(&mut q, &mut b, xfer.addr).expect("Failed to read.");
                }
            }
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn combo_write_read() {
        with_default_file(1024 * 1024 * 1024 * 256, |mut qcow_file| {
            const NUM_BLOCKS: usize = 55;
            const BLOCK_SIZE: usize = 0x1_0000;
            const OFFSET: u64 = 0x1_0000_0020;
            let data = [0x55u8; BLOCK_SIZE];
            let mut readback = [0u8; BLOCK_SIZE];
            for i in 0..NUM_BLOCKS {
                let seek_offset = OFFSET + (i as u64) * (BLOCK_SIZE as u64);
                write_all_at(&mut qcow_file, &data, seek_offset)
                    .expect("Failed to write test data.");
                // Read back the data to check it was written correctly.
                read_exact_at(&mut qcow_file, &mut readback, seek_offset).expect("Failed to read.");
                for (orig, read) in data.iter().zip(readback.iter()) {
                    assert_eq!(orig, read);
                }
            }
            // Check that address 0 is still zeros.
            read_exact_at(&mut qcow_file, &mut readback, 0).expect("Failed to read.");
            for read in readback.iter() {
                assert_eq!(*read, 0);
            }
            // Check the data again after the writes have happened.
            for i in 0..NUM_BLOCKS {
                let seek_offset = OFFSET + (i as u64) * (BLOCK_SIZE as u64);
                read_exact_at(&mut qcow_file, &mut readback, seek_offset).expect("Failed to read.");
                for (orig, read) in data.iter().zip(readback.iter()) {
                    assert_eq!(orig, read);
                }
            }

            // Clusters freed by refblock copy-on-write are marked refcount 0 and queued for
            // reuse. Every refcount-0 cluster must be accounted for in the reuse pools: a
            // refcount-0 cluster that is not tracked would be a leak, and one still referenced
            // by metadata would be corruption.
            let inner = qcow_file.inner.get_mut();
            for addr in inner.zero_refcount_clusters().unwrap() {
                assert!(
                    inner.avail_clusters.contains(&addr) || inner.unref_clusters.contains(&addr),
                    "refcount-0 cluster {addr:#x} is not tracked for reuse",
                );
            }
        });
    }

    #[test]
    fn rebuild_refcounts() {
        with_basic_file(&valid_header(), |mut disk_file: File| {
            let header = QcowHeader::new(&mut disk_file).expect("Failed to create Header.");
            let cluster_size = 65536;
            let mut raw_file =
                QcowRawFile::from(disk_file, cluster_size).expect("Failed to create QcowRawFile.");
            QcowFileInner::rebuild_refcounts(&mut raw_file, header)
                .expect("Failed to rebuild recounts.");
        });
    }

    #[cfg_attr(windows, ignore = "TODO(b/257958782): Enable large test on windows")]
    #[test]
    fn nested_qcow() {
        let tmp_dir = TempDir::new().unwrap();

        // A file `backing` is backing a qcow file `qcow.l1`, which in turn is backing another
        // qcow file.
        let backing_file_path = tmp_dir.path().join("backing");
        let _backing_file = OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&backing_file_path)
            .unwrap();

        let level1_qcow_file_path = tmp_dir.path().join("qcow.l1");
        let level1_qcow_file = OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&level1_qcow_file_path)
            .unwrap();
        let _level1_qcow_file = QcowFile::new_from_backing(
            level1_qcow_file,
            test_params(),
            backing_file_path.to_str().unwrap(),
        )
        .unwrap();

        let level2_qcow_file = tempfile().unwrap();
        let _level2_qcow_file = QcowFile::new_from_backing(
            level2_qcow_file,
            test_params(),
            level1_qcow_file_path.to_str().unwrap(),
        )
        .expect("failed to create level2 qcow file");
    }

    #[test]
    fn io_seek() {
        with_default_file(1024 * 1024 * 10, |mut qcow_file| {
            // Cursor should start at 0.
            assert_eq!(qcow_file.stream_position().unwrap(), 0);

            // Seek 1 MB from start.
            assert_eq!(
                qcow_file.seek(SeekFrom::Start(1024 * 1024)).unwrap(),
                1024 * 1024
            );

            // Rewind 1 MB + 1 byte (past beginning) - seeking to a negative offset is an error and
            // should not move the cursor.
            qcow_file
                .seek(SeekFrom::Current(-(1024 * 1024 + 1)))
                .expect_err("negative offset seek should fail");
            assert_eq!(qcow_file.stream_position().unwrap(), 1024 * 1024);

            // Seek to last byte.
            assert_eq!(
                qcow_file.seek(SeekFrom::End(-1)).unwrap(),
                1024 * 1024 * 10 - 1
            );

            // Seek to EOF.
            assert_eq!(qcow_file.seek(SeekFrom::End(0)).unwrap(), 1024 * 1024 * 10);

            // Seek past EOF is not allowed.
            qcow_file
                .seek(SeekFrom::End(1))
                .expect_err("seek past EOF should fail");
        });
    }

    #[test]
    fn io_write_read() {
        with_default_file(1024 * 1024 * 10, |mut qcow_file| {
            const BLOCK_SIZE: usize = 0x1_0000;
            let data_55 = [0x55u8; BLOCK_SIZE];
            let data_aa = [0xaau8; BLOCK_SIZE];
            let mut readback = [0u8; BLOCK_SIZE];

            qcow_file.write_all(&data_55).unwrap();
            assert_eq!(qcow_file.stream_position().unwrap(), BLOCK_SIZE as u64);

            qcow_file.write_all(&data_aa).unwrap();
            assert_eq!(qcow_file.stream_position().unwrap(), BLOCK_SIZE as u64 * 2);

            // Read BLOCK_SIZE of just 0xaa.
            assert_eq!(
                qcow_file
                    .seek(SeekFrom::Current(-(BLOCK_SIZE as i64)))
                    .unwrap(),
                BLOCK_SIZE as u64
            );
            qcow_file.read_exact(&mut readback).unwrap();
            assert_eq!(qcow_file.stream_position().unwrap(), BLOCK_SIZE as u64 * 2);
            for (orig, read) in data_aa.iter().zip(readback.iter()) {
                assert_eq!(orig, read);
            }

            // Read BLOCK_SIZE of just 0x55.
            qcow_file.rewind().unwrap();
            qcow_file.read_exact(&mut readback).unwrap();
            for (orig, read) in data_55.iter().zip(readback.iter()) {
                assert_eq!(orig, read);
            }

            // Read BLOCK_SIZE crossing between the block of 0x55 and 0xaa.
            qcow_file
                .seek(SeekFrom::Start(BLOCK_SIZE as u64 / 2))
                .unwrap();
            qcow_file.read_exact(&mut readback).unwrap();
            for (orig, read) in data_55[BLOCK_SIZE / 2..]
                .iter()
                .chain(data_aa[..BLOCK_SIZE / 2].iter())
                .zip(readback.iter())
            {
                assert_eq!(orig, read);
            }
        });
    }

    #[test]
    fn concurrent_read_write_fsync() {
        use std::sync::Arc;
        use std::thread;

        with_default_file(1024 * 1024 * 16, |qcow_file| {
            let qcow = Arc::new(qcow_file);
            const CLUSTER: usize = 65536;
            for i in 0..8usize {
                let mut buf = vec![(i as u8).wrapping_add(0x11); CLUSTER];
                assert_eq!(
                    qcow.write_at_volatile(VolatileSlice::new(&mut buf), (i * CLUSTER) as u64)
                        .unwrap(),
                    CLUSTER
                );
            }
            qcow.fsync().unwrap();

            let mut handles = Vec::new();
            for t in 0..4usize {
                let q = Arc::clone(&qcow);
                handles.push(thread::spawn(move || {
                    let mut out = vec![0u8; CLUSTER];
                    for round in 0..32usize {
                        let c = (t + round) % 4;
                        let expected = (c as u8).wrapping_add(0x11);
                        let n = q
                            .read_at_volatile(VolatileSlice::new(&mut out), (c * CLUSTER) as u64)
                            .unwrap();
                        assert_eq!(n, CLUSTER);
                        assert!(out.iter().all(|&b| b == expected));
                    }
                }));
            }

            {
                let q = Arc::clone(&qcow);
                handles.push(thread::spawn(move || {
                    for round in 0..16u8 {
                        let c = 4 + (round as usize % 4);
                        let mut buf = vec![round; CLUSTER];
                        assert_eq!(
                            q.write_at_volatile(VolatileSlice::new(&mut buf), (c * CLUSTER) as u64)
                                .unwrap(),
                            CLUSTER
                        );
                        if round % 4 == 3 {
                            q.fsync().unwrap();
                        }
                    }
                    q.fsync().unwrap();
                }));
            }

            for h in handles {
                h.join().unwrap();
            }

            for c in 4..8usize {
                let mut verify = vec![0u8; CLUSTER];
                assert_eq!(
                    qcow.read_at_volatile(VolatileSlice::new(&mut verify), (c * CLUSTER) as u64)
                        .unwrap(),
                    CLUSTER
                );
                let expected_round = 12u8 + (c - 4) as u8;
                assert!(verify.iter().all(|&b| b == expected_round));
            }
        });
    }
}
