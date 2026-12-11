pub mod gcode;
pub mod geometry;
pub mod metadata;
pub mod preprocess;
pub mod thumbnails;

pub use gcode::clean_id;
pub use metadata::{
    extract_metadata, parse_objects_from_file_header, parse_objects_from_header, GcodeMetadata,
};
pub use preprocess::{
    preprocess_file, preprocess_file_with_objects, Dialect, Mode, ObjectDefinition,
    PreprocessOptions, PreprocessSummary, IO_BUFFER_BYTES,
};
pub use thumbnails::{
    decode_base64, extract_thumbnails_from_text, parse_thumbnails_from_bytes,
    verify_image_dimensions, write_thumbnails_atomic, ExtractedThumbnail, ThumbnailFormat,
    ThumbnailInfo, ThumbnailStreamCollector,
};
