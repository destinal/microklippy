// The host end of a line to one board: block sequence numbers, acknowledgement
// and retransmission, the receive window, and command queues released by
// their minimum clocks and ordered by their requested clocks.
//
// A port of Klipper's klippy/chelper/serialqueue.c (Copyright (C) 2016-2021
// Kevin O'Connor <kevin@koconnor.net>), GPLv3, without its thread and file
// descriptors: the caller feeds received bytes in, and calls poll() for bytes
// to write and the next time to call it. Times are host ticks (mkl-time).
#![no_std]
extern crate alloc;

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use mkl_proto::block::{
    encode_block, BlockReader, MESSAGE_MAX, MESSAGE_MIN, MESSAGE_PAYLOAD_MAX, MESSAGE_SEQ_MASK, MESSAGE_TRAILER_SIZE,
};
use mkl_time::{TransportEstimate, HOST_HZ};

pub const MAX_CLOCK: u64 = 0x7fff_ffff_ffff_ffff;
pub const BACKGROUND_PRIORITY_CLOCK: u64 = 0x7fff_ffff_0000_0000;

const MIN_RTO: u64 = 25_000_000; // 0.025 s
const MAX_RTO: u64 = 5 * HOST_HZ;
const MAX_PENDING_BLOCKS: u64 = 12;
const MIN_REQTIME_DELTA: u64 = 250_000_000; // 0.250 s
const MIN_BACKGROUND_DELTA: u64 = 5_000_000; // 0.005 s

/// A command waiting to go out.
#[derive(Debug, Clone)]
pub struct Message {
    pub data: Vec<u8>,
    /// Not sent before the board's clock is expected to reach this.
    pub min_clock: u64,
    /// Sent before others with a later requested clock.
    pub req_clock: u64,
    /// Non-zero: reported back (Received::Ack) when the block carrying it is acknowledged.
    pub notify: u64,
}

impl Message {
    pub fn new(data: Vec<u8>, min_clock: u64, req_clock: u64) -> Self {
        Message {
            data,
            min_clock,
            req_clock,
            notify: 0,
        }
    }
}

#[derive(Debug, Clone)]
pub enum Received {
    /// A block with messages from the board: its payload, the host tick the
    /// block it acknowledged was sent (0 if unknown) and when it arrived.
    Block {
        payload: Vec<u8>,
        sent_time: u64,
        receive_time: u64,
    },
    /// A command sent with `notify` was acknowledged.
    Ack { notify: u64, sent_time: u64, receive_time: u64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueId(usize);

#[derive(Default)]
struct CommandQueue {
    upcoming: VecDeque<Message>,
    ready: VecDeque<Message>,
}

struct Sent {
    block: Vec<u8>,
    /// When the block will have left the wire (serialqueue's receive_time field).
    idle_time: u64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Stats {
    pub bytes_write: u64,
    pub bytes_read: u64,
    pub bytes_retransmit: u64,
    pub bytes_invalid: u64,
    pub retransmits: u64,
}

pub struct Link {
    reader: BlockReader,
    /// Host ticks a byte takes on the wire, times 1000 (0: no wire speed).
    byte_time_milli: u64,
    receive_window: usize,
    idle_time: u64,
    ce: TransportEstimate,
    last_receive_sent_time: u64,
    send_seq: u64,
    receive_seq: u64,
    ignore_nak_seq: u64,
    last_ack_seq: u64,
    retransmit_seq: u64,
    rtt_sample_seq: u64,
    sent: VecDeque<Sent>,
    srtt: u64,
    rttvar: u64,
    rto: u64,
    queues: Vec<CommandQueue>,
    ready_bytes: usize,
    upcoming_bytes: usize,
    need_ack_bytes: usize,
    last_ack_bytes: usize,
    need_kick_clock: u64,
    /// The retransmit timer: None (never), Some(t); `retransmit_now` marks a NAK's immediate one.
    retransmit_at: Option<u64>,
    retransmit_now: bool,
    command_at: Option<u64>,
    /// Commands with notify ids in blocks not yet acknowledged: (id, block seq).
    notify_queue: VecDeque<(u64, u64)>,
    pub stats: Stats,
    /// Every block written, for a log: (host tick, payload); off unless set.
    pub keep_sent: bool,
    pub sent_log: Vec<(u64, Vec<u8>)>,
}

impl Default for Link {
    fn default() -> Self {
        Self::new()
    }
}

impl Link {
    pub fn new() -> Self {
        Link {
            reader: BlockReader::new(),
            byte_time_milli: 0,
            receive_window: 0,
            idle_time: 0,
            ce: TransportEstimate::default(),
            last_receive_sent_time: 0,
            send_seq: 1,
            receive_seq: 1,
            ignore_nak_seq: 0,
            last_ack_seq: 0,
            retransmit_seq: 0,
            rtt_sample_seq: 0,
            sent: VecDeque::new(),
            srtt: 0,
            rttvar: 0,
            rto: MIN_RTO,
            queues: Vec::new(),
            ready_bytes: 0,
            upcoming_bytes: 0,
            need_ack_bytes: 0,
            last_ack_bytes: 0,
            need_kick_clock: MAX_CLOCK,
            retransmit_at: None,
            retransmit_now: false,
            command_at: None,
            notify_queue: VecDeque::new(),
            stats: Stats::default(),
            keep_sent: false,
            sent_log: Vec::new(),
        }
    }

    pub fn alloc_queue(&mut self) -> QueueId {
        self.queues.push(CommandQueue::default());
        QueueId(self.queues.len() - 1)
    }

    /// The board's line speed (SERIAL_BAUD; 10 bits a byte).
    pub fn set_wire_frequency(&mut self, baud: u64) {
        self.byte_time_milli = if baud == 0 { 0 } else { 10 * HOST_HZ * 1000 / baud };
    }

    pub fn set_receive_window(&mut self, window: usize) {
        self.receive_window = window;
    }

    pub fn set_clock_est(&mut self, ce: TransportEstimate) {
        self.ce = ce;
    }

    fn bittime(&self, bytes: usize) -> u64 {
        self.byte_time_milli * bytes as u64 / 1000
    }

    /// Queues commands to go out in order on queue `q` (serialqueue_send_batch).
    pub fn send_batch(&mut self, q: QueueId, msgs: impl IntoIterator<Item = Message>) {
        let mut first_min = None;
        for mut m in msgs {
            if m.min_clock.wrapping_add(1 << 31) < m.req_clock && m.req_clock != BACKGROUND_PRIORITY_CLOCK {
                m.min_clock = m.req_clock - (1 << 31);
            }
            if first_min.is_none() {
                first_min = Some(m.min_clock);
            }
            self.upcoming_bytes += m.data.len();
            self.queues[q.0].upcoming.push_back(m);
        }
        if let Some(mc) = first_min {
            if mc < self.need_kick_clock {
                self.need_kick_clock = 0;
                self.command_at = Some(0);
            }
        }
    }

    pub fn send(&mut self, q: QueueId, m: Message) {
        self.send_batch(q, [m]);
    }

    /// True while nothing is waiting, in flight or unacknowledged.
    pub fn idle(&self) -> bool {
        self.sent.is_empty() && self.ready_bytes == 0 && self.upcoming_bytes == 0
    }

    pub fn rto(&self) -> u64 {
        self.rto
    }

    pub fn srtt(&self) -> u64 {
        self.srtt
    }

    /// Bytes read from the board at host tick `now`.
    pub fn receive(&mut self, now: u64, data: &[u8]) -> Vec<Received> {
        let mut out = Vec::new();
        self.reader.push(data);
        let before = self.reader.invalid_bytes;
        while let Some(block) = self.reader.next_block() {
            self.handle_block(now, &block, &mut out);
        }
        self.stats.bytes_invalid += self.reader.invalid_bytes - before;
        out
    }

    fn update_receive_seq(&mut self, now: u64, rseq: u64) {
        let mut sent_seq = self.receive_seq;
        loop {
            let Some(sent) = self.sent.pop_front() else {
                self.send_seq = rseq;
                self.last_receive_sent_time = 0;
                break;
            };
            self.need_ack_bytes -= sent.block.len();
            sent_seq += 1;
            if rseq == sent_seq {
                self.last_receive_sent_time = sent.idle_time;
                self.last_ack_bytes = sent.block.len();
                break;
            }
        }
        self.receive_seq = rseq;
        self.command_at = Some(0);
        if self.rtt_sample_seq != 0 && rseq > self.rtt_sample_seq && self.last_receive_sent_time != 0 {
            let delta = now.saturating_sub(self.last_receive_sent_time);
            if self.srtt == 0 {
                self.rttvar = delta / 2;
                self.srtt = delta * 10;
            } else {
                self.rttvar = (3 * self.rttvar + self.srtt.abs_diff(delta)) / 4;
                self.srtt = (7 * self.srtt + delta) / 8;
            }
            let rttvar4 = (self.rttvar * 4).max(1_000_000);
            self.rto = (self.srtt + rttvar4).clamp(MIN_RTO, MAX_RTO);
            self.rtt_sample_seq = 0;
        }
        match self.sent.front() {
            None => self.retransmit_at = None,
            Some(s) => {
                self.retransmit_at = Some(now + self.rto + self.bittime(s.block.len()));
                self.retransmit_now = false;
            }
        }
    }

    fn handle_block(&mut self, now: u64, block: &[u8], out: &mut Vec<Received>) {
        let len = block.len();
        let rseq_delta = (block[1].wrapping_sub(self.receive_seq as u8)) & MESSAGE_SEQ_MASK;
        let rseq = self.receive_seq + rseq_delta as u64;
        if rseq != self.receive_seq {
            if rseq > self.send_seq && self.receive_seq != 1 {
                // an acknowledgement of a block never sent
                self.stats.bytes_invalid += len as u64;
                return;
            }
            self.update_receive_seq(now, rseq);
        }
        self.stats.bytes_read += len as u64;
        // commands whose blocks are now acknowledged
        let wake_seq = rseq.saturating_sub(1 + if len > MESSAGE_MIN { 1 } else { 0 });
        while let Some(&(id, seq)) = self.notify_queue.front() {
            if seq > wake_seq {
                break;
            }
            self.notify_queue.pop_front();
            out.push(Received::Ack {
                notify: id,
                sent_time: self.last_receive_sent_time,
                receive_time: now,
            });
        }
        if len == MESSAGE_MIN {
            // an acknowledgement alone, or a NAK
            if self.last_ack_seq < rseq {
                self.last_ack_seq = rseq;
            } else if rseq > self.ignore_nak_seq && !self.sent.is_empty() {
                self.retransmit_at = Some(now);
                self.retransmit_now = true;
            }
        } else {
            let sent_time = if rseq > self.retransmit_seq {
                self.last_receive_sent_time
            } else {
                0
            };
            let receive_time = now.saturating_sub(self.bittime(len));
            out.push(Received::Block {
                payload: block[2..len - MESSAGE_TRAILER_SIZE].to_vec(),
                sent_time,
                receive_time,
            });
        }
    }

    /// Runs whatever is due at `now`: returns the bytes to write and the next
    /// host tick to call again (None: only after new input or commands).
    pub fn poll(&mut self, now: u64) -> (Vec<u8>, Option<u64>) {
        let mut out = Vec::new();
        if let Some(t) = self.retransmit_at {
            if t <= now {
                let next = self.retransmit(now, &mut out);
                self.retransmit_at = Some(next);
                self.retransmit_now = false;
            }
        }
        if let Some(t) = self.command_at {
            if t <= now {
                self.command_at = self.command_event(now, &mut out);
            }
        }
        let next = match (self.retransmit_at, self.command_at) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        (out, next)
    }

    fn retransmit(&mut self, now: u64, out: &mut Vec<u8>) -> u64 {
        let start = out.len();
        out.push(mkl_proto::block::MESSAGE_SYNC);
        let mut first_len = 0;
        for s in &self.sent {
            out.extend_from_slice(&s.block);
            if first_len == 0 {
                first_len = s.block.len() + 1;
            }
        }
        let n = out.len() - start;
        self.stats.bytes_retransmit += n as u64;
        self.stats.retransmits += 1;
        if self.retransmit_now {
            self.ignore_nak_seq = self.receive_seq.max(self.retransmit_seq);
        } else {
            self.rto = (self.rto * 2).min(MAX_RTO);
            self.ignore_nak_seq = self.send_seq;
        }
        self.retransmit_seq = self.send_seq;
        self.rtt_sample_seq = 0;
        self.idle_time = now + self.bittime(n);
        now + self.rto + self.bittime(first_len)
    }

    fn build_and_send(&mut self, pending: usize, now: u64, out: &mut Vec<u8>) -> usize {
        let mut payload: Vec<u8> = Vec::with_capacity(MESSAGE_PAYLOAD_MAX);
        while self.ready_bytes > 0 {
            // the ready message with the lowest requested clock
            let mut best: Option<(usize, u64)> = None;
            for (i, q) in self.queues.iter().enumerate() {
                if let Some(m) = q.ready.front() {
                    if best.is_none_or(|(_, c)| m.req_clock < c) {
                        best = Some((i, m.req_clock));
                    }
                }
            }
            let Some((qi, _)) = best else { break };
            let mlen = self.queues[qi].ready.front().map(|m| m.data.len()).unwrap_or(0);
            if payload.len() + mlen > MESSAGE_PAYLOAD_MAX {
                break;
            }
            let m = self.queues[qi].ready.pop_front().unwrap();
            payload.extend_from_slice(&m.data);
            self.ready_bytes -= m.data.len();
            if m.notify != 0 {
                self.notify_queue.push_back((m.notify, self.send_seq));
            }
        }
        let block = encode_block(self.send_seq, &payload);
        let len = block.len();
        let idle = now.max(self.idle_time) + self.bittime(pending + len);
        if self.sent.is_empty() {
            self.retransmit_at = Some(idle + self.rto);
            self.retransmit_now = false;
        }
        if self.rtt_sample_seq == 0 {
            self.rtt_sample_seq = self.send_seq;
        }
        if self.keep_sent {
            self.sent_log.push((now, payload));
        }
        self.send_seq += 1;
        self.need_ack_bytes += len;
        out.extend_from_slice(&block);
        self.sent.push_back(Sent { block, idle_time: idle });
        len
    }

    /// When the next block may go out: Some(now) at once, None never (until
    /// something changes), or a later tick (check_send_command()).
    fn check_send(&mut self, pending: usize, now: u64) -> Option<u64> {
        if self.send_seq - self.receive_seq >= MAX_PENDING_BLOCKS {
            return None;
        }
        if self.send_seq > self.receive_seq && self.receive_window > 0 {
            let mut need = self.need_ack_bytes + MESSAGE_MAX;
            if self.last_ack_seq < self.receive_seq {
                need += self.last_ack_bytes;
            }
            if need > self.receive_window {
                return None;
            }
        }
        let idle = now.max(self.idle_time) + self.bittime(pending + MESSAGE_MIN);
        let ack_clock = if self.ce.valid() {
            self.ce.clock_at(idle).max(0) as u64
        } else {
            0
        };
        let mut min_stalled = MAX_CLOCK;
        let mut min_ready = MAX_CLOCK;
        for q in self.queues.iter_mut() {
            while let Some(m) = q.upcoming.front() {
                if ack_clock < m.min_clock {
                    min_stalled = min_stalled.min(m.min_clock);
                    break;
                }
                let m = q.upcoming.pop_front().unwrap();
                self.upcoming_bytes -= m.data.len();
                self.ready_bytes += m.data.len();
                q.ready.push_back(m);
            }
            if let Some(m) = q.ready.front() {
                let mut req = m.req_clock;
                if req == BACKGROUND_PRIORITY_CLOCK {
                    let bg = if pending > 0 { idle } else { self.idle_time };
                    req = if self.ce.valid() {
                        self.ce.clock_at(bg + MIN_REQTIME_DELTA + MIN_BACKGROUND_DELTA).max(0) as u64
                    } else {
                        0
                    };
                }
                min_ready = min_ready.min(req);
            }
        }
        if self.ready_bytes >= MESSAGE_PAYLOAD_MAX {
            return Some(now);
        }
        if !self.ce.valid() {
            if self.ready_bytes > 0 {
                return Some(now);
            }
            self.need_kick_clock = MAX_CLOCK;
            return None;
        }
        let reqclock_delta = (MIN_REQTIME_DELTA as i128 * self.ce.num / self.ce.den) as u64;
        if min_ready <= ack_clock + reqclock_delta {
            return Some(now);
        }
        let mut want = min_ready - reqclock_delta;
        if min_stalled < want {
            want = min_stalled;
        }
        self.need_kick_clock = want;
        Some(idle + self.ce.time_for((want - ack_clock) as i128).max(0) as u64)
    }

    fn command_event(&mut self, now: u64, out: &mut Vec<u8>) -> Option<u64> {
        let mut pending = 0usize;
        loop {
            let wake = self.check_send(pending, now);
            let now_send = wake == Some(now);
            if !now_send || pending + MESSAGE_MAX > MESSAGE_MAX * MAX_PENDING_BLOCKS as usize {
                if pending > 0 {
                    self.stats.bytes_write += pending as u64;
                    self.idle_time = now.max(self.idle_time) + self.bittime(pending);
                    pending = 0;
                }
                if !now_send {
                    return wake;
                }
            }
            pending += self.build_and_send(pending, now, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mkl_proto::block::encode_block;

    fn board_ack(seq: u64) -> Vec<u8> {
        encode_block(seq, &[])
    }

    #[test]
    fn sends_and_is_acknowledged() {
        let mut l = Link::new();
        let q = l.alloc_queue();
        l.send(
            q,
            Message {
                data: alloc::vec![1, 0, 40],
                min_clock: 0,
                req_clock: 0,
                notify: 7,
            },
        );
        let (bytes, next) = l.poll(1000);
        assert_eq!(&bytes[..5], &[8, 0x11, 1, 0, 40]);
        assert!(next.is_some());
        // the board answers with seq 2 (it expects block 2 next)
        let r = l.receive(2000, &board_ack(2));
        assert!(matches!(r[0], Received::Ack { notify: 7, .. }));
        assert!(l.idle());
    }

    #[test]
    fn retransmits_when_not_acknowledged() {
        let mut l = Link::new();
        let q = l.alloc_queue();
        l.send(q, Message::new(alloc::vec![5], 0, 0));
        let (b1, next) = l.poll(0);
        let t = next.unwrap();
        assert!(t >= MIN_RTO);
        let (b2, _) = l.poll(t);
        assert_eq!(b2[0], 0x7e);
        assert_eq!(&b2[1..], &b1[..]);
        assert_eq!(l.stats.retransmits, 1);
    }

    #[test]
    fn holds_commands_until_their_clock() {
        let mut l = Link::new();
        let q = l.alloc_queue();
        // a board at 1 tick per ns, clock = host time
        l.set_clock_est(TransportEstimate {
            conv_time: 0,
            conv_clock: 0,
            num: 1,
            den: 1,
            last_clock: 0,
        });
        l.send(q, Message::new(alloc::vec![9], 2 * HOST_HZ, 2 * HOST_HZ));
        let (b, next) = l.poll(0);
        assert!(b.is_empty());
        let t = next.unwrap();
        assert!(t > HOST_HZ && t <= 2 * HOST_HZ, "{t}");
        let (b, _) = l.poll(2 * HOST_HZ);
        assert!(!b.is_empty());
    }
}
