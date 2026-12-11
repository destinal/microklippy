// A text log of every message on the boards' lines, in the form scribbler's
// capture writes (messages.txt), for comparing with what Klipper sends.

use mkl_proto::block::BlockReader;
use mkl_proto::{Dictionary, Msg};
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::Arc;

pub struct WireLog {
    out: BufWriter<File>,
    names: Vec<String>,
    dicts: HashMap<usize, Arc<Dictionary>>,
    tx: HashMap<usize, BlockReader>,
    /// The sequence number each board's next new block has (any other is a retransmission, which
    /// the board does not run again: logged as such, not decoded again).
    next_seq: HashMap<usize, u8>,
}

impl WireLog {
    pub fn create(path: &str, names: Vec<String>) -> std::io::Result<Self> {
        let mut out = BufWriter::new(File::create(path)?);
        writeln!(
            out,
            "# microklippy's messages on the boards' lines. Time: seconds of host time."
        )?;
        writeln!(
            out,
            "# -> from microklippy to the board, <- from the board; seq: the block's sequence number."
        )?;
        Ok(WireLog {
            out,
            names,
            dicts: HashMap::new(),
            tx: HashMap::new(),
            next_seq: HashMap::new(),
        })
    }

    pub fn set_dict(&mut self, board: usize, d: Arc<Dictionary>) {
        self.dicts.insert(board, d);
    }

    fn dict(&self, board: usize) -> Arc<Dictionary> {
        self.dicts
            .get(&board)
            .cloned()
            .unwrap_or_else(|| Arc::new(Dictionary::default_messages()))
    }

    pub fn sent(&mut self, board: usize, t: u64, bytes: &[u8]) {
        let d = self.dict(board);
        let name = self.names.get(board).cloned().unwrap_or_default();
        let r = self.tx.entry(board).or_default();
        r.push(bytes);
        let mut lines = Vec::new();
        while let Some(b) = r.next_block() {
            let seq = b[1] & 0x0f;
            let payload = &b[2..b.len() - 3];
            let next = self.next_seq.get(&board).copied();
            let identify = d
                .decode_commands(payload)
                .is_ok_and(|m| m.first().is_some_and(|m| m.name() == "identify"));
            if let Some(n) = next.filter(|_| !identify) {
                // (a new block always has the next number: any other is one sent again, up to all
                // the blocks not yet acknowledged)
                if seq != n {
                    lines.push(format!(
                        "{:>14.9} {:<8} -> seq={:x} (retransmission)",
                        t as f64 / 1e9,
                        name,
                        seq
                    ));
                    continue;
                }
            }
            self.next_seq.insert(board, (seq + 1) & 0x0f);
            match d.decode_commands(payload) {
                Ok(msgs) if msgs.is_empty() => {}
                Ok(msgs) => {
                    for m in msgs {
                        lines.push(format!(
                            "{:>14.9} {:<8} -> seq={:x} {}",
                            t as f64 / 1e9,
                            name,
                            seq,
                            m.to_text()
                        ));
                    }
                }
                Err(e) => lines.push(format!("{:>14.9} {:<8} -> seq={:x} ({e})", t as f64 / 1e9, name, seq)),
            }
        }
        for l in lines {
            let _ = writeln!(self.out, "{l}");
        }
        let _ = self.out.flush();
    }

    pub fn received(&mut self, board: usize, t: u64, msgs: &[Msg]) {
        let name = self.names.get(board).cloned().unwrap_or_default();
        for m in msgs {
            let _ = writeln!(self.out, "{:>14.9} {:<8} <- {}", t as f64 / 1e9, name, m.to_text());
        }
    }

    pub fn note(&mut self, t: u64, text: &str) {
        let _ = writeln!(self.out, "{:>14.9} --       {}", t as f64 / 1e9, text);
        let _ = self.out.flush();
    }
}
