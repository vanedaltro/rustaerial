//! Prints the XML schema of the aerial block. After a change of its elements:
//!
//! ```sh
//! cargo run -p rustaerial-format --example schema > schema/aerial.xsd
//! ```

fn main() {
    print!("{}", rustaerial_format::aerial_schema());
}
