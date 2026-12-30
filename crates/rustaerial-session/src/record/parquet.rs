use std::io;
use std::sync::Arc;

use parquet::basic::{Repetition, Type as Kind};
use parquet::data_type::{DoubleType, Int64Type};
use parquet::errors::ParquetError;
use parquet::file::metadata::{FileMetaData, ParquetMetaData, ParquetMetaDataWriter};
use parquet::file::properties::WriterProperties;
use parquet::file::writer::SerializedFileWriter;
use parquet::schema::types::Type;

use super::file::GrowingFile;

/// Apache Parquet: columns of numbers, without compression.
///
/// A Parquet file ends with the list of its parts, and without it nothing can be read.
/// So the list is written again after each part, and an interrupted run leaves a file
/// with everything up to the last part.
pub(super) struct Parquet {
    file: GrowingFile,
    /// Makes the bytes of the parts, in memory.
    writer: SerializedFileWriter<Vec<u8>>,
    times: Vec<f64>,
    copies: Vec<i64>,
    columns: Vec<Vec<f64>>,
    /// The rows in the file.
    rows: usize,
}

/// The first parts have this many rows: 5 s at 100 Hz.
const FEWEST_ROWS: usize = 512;
/// No part is larger, so that the memory stays small.
const MOST_BYTES: usize = 1 << 25;

impl Parquet {
    pub fn new(file: GrowingFile, columns: &[String]) -> io::Result<Self> {
        let field = |name: &String, kind| {
            let field = Type::primitive_type_builder(name, kind);
            field.with_repetition(Repetition::REQUIRED).build().map(Arc::new)
        };
        let kinds = [Kind::DOUBLE, Kind::INT64];
        let kinds = kinds.into_iter().chain(std::iter::repeat(Kind::DOUBLE));
        let fields: Result<Vec<_>, _> =
            columns.iter().zip(kinds).map(|(name, kind)| field(name, kind)).collect();
        let schema = Type::group_type_builder("recording")
            .with_fields(fields.map_err(other)?)
            .build()
            .map_err(other)?;
        let properties = WriterProperties::builder()
            .set_created_by(concat!("rustaerial ", env!("CARGO_PKG_VERSION")).into())
            // Most numbers are different from all others.
            .set_dictionary_enabled(false)
            // It would come after all parts.
            .set_offset_index_disabled(true)
            .build();
        let writer = SerializedFileWriter::new(Vec::new(), Arc::new(schema), Arc::new(properties));
        let mut parquet = Self {
            file,
            writer: writer.map_err(other)?,
            times: Vec::new(),
            copies: Vec::new(),
            columns: vec![Vec::new(); columns.len().saturating_sub(2)],
            rows: 0,
        };
        parquet.write()?;
        Ok(parquet)
    }

    pub fn add(&mut self, time: f64, copy: usize, numbers: &[f64]) -> io::Result<()> {
        self.times.push(time);
        // There are at most 2^32 copies.
        self.copies.push(i64::try_from(copy).unwrap_or(i64::MAX));
        for (column, number) in self.columns.iter_mut().zip(numbers) {
            column.push(*number);
        }
        // Parts that grow with the file keep their number small. Their size depends only
        // on the rows, so equal runs give equal files.
        let most = MOST_BYTES / (8 * (self.columns.len() + 2));
        let full = (self.rows / 8).clamp(FEWEST_ROWS, most.max(FEWEST_ROWS));
        if self.times.len() < full { Ok(()) } else { self.write() }
    }

    /// Writes the rows that are not in the file yet as one part, and the list of all
    /// parts.
    pub fn write(&mut self) -> io::Result<()> {
        if !self.times.is_empty() {
            self.add_part().map_err(other)?;
            self.rows += self.times.len();
            self.times.clear();
            self.copies.clear();
            self.columns.iter_mut().for_each(Vec::clear);
        }
        self.writer.flush()?;
        let part = std::mem::take(self.writer.inner_mut());
        let footer = self.list_of_parts().map_err(other)?;
        self.file.append(&part, footer)
    }

    fn add_part(&mut self) -> Result<(), ParquetError> {
        let missing = || ParquetError::General("a column is missing".into());
        let mut group = self.writer.next_row_group()?;
        let mut column = group.next_column()?.ok_or_else(missing)?;
        column.typed::<DoubleType>().write_batch(&self.times, None, None)?;
        column.close()?;
        let mut column = group.next_column()?.ok_or_else(missing)?;
        column.typed::<Int64Type>().write_batch(&self.copies, None, None)?;
        column.close()?;
        for numbers in &self.columns {
            let mut column = group.next_column()?.ok_or_else(missing)?;
            column.typed::<DoubleType>().write_batch(numbers, None, None)?;
            column.close()?;
        }
        group.close()?;
        Ok(())
    }

    fn list_of_parts(&self) -> Result<Vec<u8>, ParquetError> {
        let properties = self.writer.properties();
        let schema = Arc::new(self.writer.schema_descr().clone());
        let file = FileMetaData::new(
            properties.writer_version().as_num(),
            i64::try_from(self.rows).unwrap_or(i64::MAX),
            Some(properties.created_by().to_owned()),
            None,
            schema,
            None,
        );
        let list = ParquetMetaData::new(file, self.writer.flushed_row_groups().to_vec());
        let mut footer = Vec::new();
        ParquetMetaDataWriter::new(&mut footer, &list).finish()?;
        Ok(footer)
    }
}

fn other(error: ParquetError) -> io::Error {
    io::Error::other(error)
}
