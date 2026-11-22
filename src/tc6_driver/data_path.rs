//! Data path: data chunks in both directions, driven by `on_interrupt`
//! (TC6 spec Sections 7.3 and 7.7).

use super::*;

/// What [`TC6HighPrio::on_interrupt`] needs from its caller next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[must_use = "on CallAgain the caller must arrange another on_interrupt call, or the data path stalls"]
pub enum Service {
    /// Nothing more to do until the next interrupt (chip IRQ, transfer completion) or
    /// transmit signal.
    WaitForInterrupt,
    /// Stopped at [`TC6HighPrio::MAX_CHUNKS_PER_CALL`] with work left. The chip will **not**
    /// raise another interrupt for it: call `on_interrupt` again soon.
    CallAgain,
}

impl<'s, T, const RX_N: usize, const TX_N: usize> TC6HighPrio<'s, T, RX_N, TX_N>
where
    T: Tc6Interface,
{
    /// Service the chip. Call this from every interrupt source the chip/interface can raise: the
    /// TC6 chip's own IRQ pin *and* whatever signals SPI/DMA transfer completion (often a separate
    /// vector), and whenever the [`ServiceSignal`] fires (it starts a transmit from idle). It is
    /// re-entrant/idempotent - it just re-checks `driver_state` /
    /// [`Tc6Interface::transfer_complete`] rather than assuming which source triggered it, so
    /// spurious or overlapping calls are fine.
    ///
    /// # Draining and interface requirements
    ///
    /// One call services the chip until there is nothing left to do: after each chunk completes
    /// the footer's `RCA` (receive chunks available) and `TXC` (transmit credits) are read, and
    /// the loop keeps issuing chunks while the MAC-PHY still has receive data buffered or the
    /// host has a transmit chunk it has credit to send (TC6 spec Section 7.7).
    ///
    /// The loop also stops whenever [`Tc6Interface::transfer_complete`] reports a transfer still
    /// in flight (`Ok(false)`), which is how a DMA/async interface hands control back between
    /// chunks; the completion interrupt re-enters here. A transfer that is already complete when
    /// polled (any blocking interface, or a DMA transfer that beat the CPU) keeps the loop going,
    /// so at most [`Self::MAX_CHUNKS_PER_CALL`] chunks are completed per call to bound the time
    /// spent in the interrupt.
    ///
    /// # The return value: call again, or wait
    ///
    /// The MAC-PHY only re-asserts IRQ_N on a *transition* (spec Section 7.7): receive data
    /// arriving after a footer that reported `RCA = 0`, transmit credits reaching `TXCTHRESH`
    /// after a footer below it, or a new extended-status event. If this function stops with work
    /// still pending, no interrupt will come for it. So when it returns
    /// [`Service::CallAgain`] the caller **must** arrange another call soon (pend the interrupt
    /// again, re-spawn the task, ...); otherwise the data path stalls. Returning through the
    /// caller rather than looping here lets equal- or higher-priority work run in between.
    /// [`Service::WaitForInterrupt`] means the next interrupt or transmit signal is enough.
    ///
    /// `WaitForInterrupt` is also returned when the chip has receive data but the receive ring
    /// has no room for another frame: calling again could not make progress until the
    /// application takes frames out of the ring.
    pub fn on_interrupt(&mut self) -> Result<Service, T::Error> {
        let mut chunks = 0u32;
        loop {
            match self.driver_state {
                TC6DriverState::Idle => {
                    self.handle_idle()?;
                    if matches!(self.driver_state, TC6DriverState::Idle) {
                        // `handle_idle` started nothing (not configured yet, or no receive
                        // buffer / transmit frame available) - stop; calling again can't help.
                        return Ok(Service::WaitForInterrupt);
                    }
                }
                TC6DriverState::WaitingForTransmitComplete
                | TC6DriverState::WaitingForControlComplete => {
                    if !self.interface.transfer_complete()? {
                        // In flight: the transfer-complete interrupt brings us back.
                        return Ok(Service::WaitForInterrupt);
                    }
                    if matches!(self.driver_state, TC6DriverState::WaitingForControlComplete) {
                        self.handle_control_complete()?;
                    } else {
                        self.handle_transmit_complete()?;
                    }
                    // The completion refreshed `rx_chunks_available` / `tx_credits` from the
                    // footer. Stop unless the chip still has receive data or a credited transmit
                    // is waiting (spec Section 7.7: stop reading at RCA = 0).
                    if !self.data_path_has_work() {
                        return Ok(Service::WaitForInterrupt);
                    }
                    chunks += 1;
                    if chunks >= Self::MAX_CHUNKS_PER_CALL {
                        debug!(
                            "tc6: on_interrupt completed {} chunks with work left - CallAgain",
                            Self::MAX_CHUNKS_PER_CALL
                        );
                        return Ok(Service::CallAgain);
                    }
                }
            }
        }
    }

    /// Most transfers (data chunks or control transactions) one [`on_interrupt`] call completes
    /// before it returns [`Service::CallAgain`]. Only reachable when transfers complete as fast
    /// as they are polled (a blocking interface, or DMA outrunning the CPU). At 15 MHz SPI, 64
    /// chunks of 68 bytes take about 2.3 ms.
    ///
    /// [`on_interrupt`]: Self::on_interrupt
    pub const MAX_CHUNKS_PER_CALL: u32 = 64;

    /// Whether [`on_interrupt`](Self::on_interrupt) should issue another data chunk rather than
    /// stop and wait for the next interrupt (TC6 spec Section 7.7): a queued control transaction
    /// always counts; otherwise keep going while the MAC-PHY still has receive chunks buffered
    /// (`RCA` > 0), a multi-block receive frame is half-reassembled, or a transmit chunk is
    /// waiting and the chip has a credit for it (`TXC` > 0).
    fn data_path_has_work(&self) -> bool {
        if self.pending_control.is_some() {
            return true;
        }
        if !self.sync_established {
            return false;
        }
        if self.rx_chunks_available > 0 {
            return true;
        }
        if self
            .current_receive_buffer
            .as_ref()
            .is_some_and(|b| !b.as_slice().is_empty())
        {
            // partway through reassembling a multi-block receive frame
            return true;
        }
        if self.tx_credits > 0 && (self.current_transmit_buffer.is_some() || self.tx_frame_ready())
        {
            return true;
        }
        false
    }

    /// Whether the low-prio side has committed a transmit frame that is not yet being sent.
    /// Only meaningful while `current_transmit_buffer` is `None` (there is one read grant per
    /// ring, and the in-flight frame holds it). Dropping the peeked grant without `release()`
    /// keeps the frame in the ring.
    fn tx_frame_ready(&self) -> bool {
        self.tx_consumer.read().is_ok()
    }

    pub(super) fn handle_transmit_complete(&mut self) -> Result<(), T::Error> {
        // Copy the 4 footer bytes out of this chunk's MISO region: the 68-byte window past the
        // in-flight receive frame's data, or the scratch buffer for a transmit-only /
        // rx-ring-full chunk.
        let footer_bytes: [u8; 4] = {
            let region: &mut [u8] = if let Some(receive_frame) =
                self.current_receive_buffer.as_mut()
            {
                // A block send has completed, so the chip has written 64 payload + 4 footer
                // bytes into the 68 bytes past the frame data so far.
                receive_frame.get_mut_at_end(68)
            } else if self.current_transmit_buffer.is_some() {
                &mut self.scratch_buffer
            } else {
                unreachable!(
                    "transfer completed with neither a receive frame to fill nor a transmit frame in flight"
                )
            };
            region[64..68].try_into().unwrap()
        };
        let footer = tc6_footer::ReceiveFooter::from_bytes(footer_bytes);

        // TC6 spec 7.5.1: on a transmit-header parity error the MAC-PHY streams the constant
        // 0xC0000001 (HDRB = 1, EXST = 1, valid odd parity) from the second 32-bit word onward
        // in place of the footer, and ignores the chunk. Bit errors on MISO instead surface as
        // a failed footer parity check. Either way nothing in the footer is trustworthy and the
        // chunk was not accepted: leave the transmit cursor where it is so the same block is
        // re-issued by the next `handle_idle`, and don't touch RCA / TXC / SYNC / EXST / DV.
        // Restore any real frame bytes borrowed to carry a joined continuation header first.
        if !footer.parity_ok() || footer.hdrb() {
            warn!(
                "tc6: data chunk footer rejected (parity_ok={}, hdrb={}) - re-issuing chunk",
                footer.parity_ok(),
                footer.hdrb()
            );
            // cursor is only non-zero while a multi-block transmit is in flight
            let cursor = self.current_transmit_buffer_cursor;
            if cursor != 0
                && let Some(frame) = self.current_transmit_buffer.as_mut()
            {
                frame.as_mut_slice()[cursor - 4..cursor].copy_from_slice(&self.scratch_header);
            }
            self.driver_state = TC6DriverState::Idle;
            return Ok(());
        }

        // Footer trustworthy from here on: the transmit chunk was accepted, so advance past it
        // (restoring the 4 bytes a joined continuation header borrowed) and free the frame once
        // its last block has gone out.
        if self.current_transmit_buffer.is_some() {
            let cursor = self.current_transmit_buffer_cursor;
            // A continuation block (cursor != 0) was sent as a joined header+data chunk, which
            // meant overwriting the 4 real frame bytes at [cursor-4, cursor) with the chunk
            // header. Those bytes were already transmitted in the previous block; restore them
            // from `scratch_header` so the frame stays intact (needed for any retransmit).
            if cursor != 0 {
                let frame = self.current_transmit_buffer.as_mut().unwrap();
                frame.as_mut_slice()[cursor - 4..cursor].copy_from_slice(&self.scratch_header);
            }

            self.current_transmit_buffer_cursor += 64;
            // if we have reached the end of the current transmit frame, release its record
            if self.current_transmit_buffer_cursor
                >= self
                    .current_transmit_buffer
                    .as_ref()
                    .unwrap()
                    .as_slice()
                    .len()
            {
                let frame = self.current_transmit_buffer.take().unwrap();
                frame.into_grant().release();
                self.current_transmit_buffer_cursor = 0;
            }
        }

        // Every footer carries the chip's live RCA / TXC counters; refresh our copies so the
        // `on_interrupt` drain loop knows whether to keep going (spec Section 7.7).
        self.rx_chunks_available = footer.rca();
        self.tx_credits = footer.txc();
        // Every receive footer mirrors CONFIG0.SYNC. Losing it after bring-up means the chip
        // reset itself; flag that the host needs to re-run `configure` (spec Section 7.7).
        if self.sync_established && !footer.sync() {
            warn!("tc6: receive footer reports SYNC=0 - MAC-PHY reset itself, re-run configure()");
            self.sync_established = false;
        }
        // Extended status (spec Section 7.3.7 / 7.7): a STATUS0 / STATUS1 bit is set and
        // unmasked. Latch it so the application can run `service_extended_status()` (a control
        // read of STATUS0 + write-1-to-clear) from a context where blocking control I/O is OK.
        if footer.exst() {
            if !self.extended_status_pending {
                warn!(
                    "tc6: data footer EXST=1 - STATUS0 needs servicing (call service_extended_status)"
                );
            }
            self.extended_status_pending = true;
        }
        if footer.dv() {
            self.handle_data_valid(footer)?;
        }
        self.driver_state = TC6DriverState::Idle;
        Ok(())
    }

    fn handle_data_valid(&mut self, footer: ReceiveFooter) -> Result<(), T::Error> {
        // If we have no receive buffer we sent NORX = 1 (rx ring full) and the chip should
        // have returned DV = 0. A DV = 1 here means a footer bit error slipped past the parity
        // check or the chip is desynced - drop the chunk rather than unwrap a `None`.
        if self.current_receive_buffer.is_none() {
            warn!("tc6: footer DV=1 with no receive buffer (NORX chunk / desync) - dropping chunk");
            return Ok(());
        }

        let sv = footer.sv();
        let ev = footer.ev();
        // SWO is 4 bits (start <= 60) and EBO is 6 bits (end <= 64), so these can't themselves
        // run off a 64-byte payload; the checks below are about ordering and buffer capacity.
        let start = footer.swo() as usize * 4;
        let end = footer.ebo() as usize + 1;
        let (fresh, spare) = {
            let f = self.current_receive_buffer.as_ref().unwrap();
            (f.as_slice().is_empty(), f.spare_capacity())
        };
        // `handle_idle` only hands out a receive window after checking it fits, and the chip
        // writes at most that window. Anything else means the interface wrote past memory we
        // own: the heap is already corrupt, so stop here rather than carry on.
        assert!(
            spare >= RX_CHUNK_WINDOW,
            "tc6: receive chunk landed outside the FrameBuffer (spare {} < {})",
            spare,
            RX_CHUNK_WINDOW
        );

        // A fresh buffer seeing SV=1 EV=1 with the end at or before the start: the EV belongs
        // to a frame that was already dropped (e.g. oversize, see `handle_idle`), and the SV
        // starts a new one in the same chunk (spec 7.3.8.1 concatenation). Keep the new frame.
        let ev = ev && !(fresh && sv && end <= start);

        // Reject footer field combinations the framing rules forbid (spec 7.3.7 / 7.3.8.1)
        // instead of feeding them to `add_len`. In every case the in-progress frame is
        // unrecoverable, so drop it and wait for the next SV.
        let bail = if fresh && !sv {
            Some("DV=1 SV=0 on a fresh receive frame (data valid without start)")
        } else if !fresh && sv && !ev {
            Some("SV=1 EV=0 mid-frame (repeated frame start)")
        } else if !fresh && sv && ev && footer.ebo() >= footer.swo() * 4 {
            Some("frame concatenation with EBO >= 4*SWO (overlapping frames)")
        } else {
            None
        };
        if let Some(why) = bail {
            warn!(
                "tc6: receive framing rejected ({}) - dropping in-progress frame",
                why
            );
            self.current_receive_buffer = None;
            self.extra_start_buffer = None;
            return Ok(());
        }

        let frame_done: bool;
        if fresh {
            // guarded above: SV is set, and when EV is set `start < end <= 64`.
            let receive_frame = self.current_receive_buffer.as_mut().unwrap();
            receive_frame.set_start(start);
            if ev {
                receive_frame.add_len(end - start);
                frame_done = true;
            } else {
                receive_frame.add_len(64 - start);
                frame_done = false;
            }
        } else {
            if sv {
                // SV && EV here (guarded): this chunk carries the end of the current frame and
                // the start of the next one. Stash the next frame's bytes so the following
                // receive buffer starts with them. `spare >= 64` was checked above.
                let receive_frame = self.current_receive_buffer.as_mut().unwrap();
                let next_start =
                    heapless::Vec::<u8, 64>::from_slice(&receive_frame.get_mut_at_end(64)[start..])
                        .unwrap();
                self.extra_start_buffer = Some(next_start);
            }
            let receive_frame = self.current_receive_buffer.as_mut().unwrap();
            if ev {
                receive_frame.add_len(end);
                frame_done = true;
            } else {
                // DV set, EV/SV clear: the whole 64-byte block is frame data.
                receive_frame.add_len(64);
                frame_done = false;
            }
        }

        if frame_done {
            let mut frame = self.current_receive_buffer.take().unwrap();
            // Frame Drop (spec Section 7.3.7): the MAC-PHY sets FD at end-of-frame when the frame
            // must be discarded (e.g. it overflowed the receive buffer). FD is only meaningful
            // with EV = 1, which is exactly the `frame_done` case. Free the buffer instead of
            // handing a truncated/corrupt frame up to smoltcp.
            if footer.fd() {
                warn!(
                    "tc6: receive footer FD=1 - dropping this frame ({} bytes)",
                    frame.as_slice().len()
                );
                // `frame` drops here: an uncommitted grant aborts, giving the space back
            } else {
                trace!(
                    "tc6: received frame complete ({} bytes), handing to low-prio",
                    frame.as_slice().len()
                );
                // Commit just the meta header + region up to the frame end; the rest of the
                // worst-case grant (and the 68-byte receive window) goes back to the ring.
                frame.write_meta();
                let used = frame.record_len() as u16; // <= RX_GRANT, checked in `split`
                frame.into_grant().commit(used);
            }
        }
        Ok(())
    }

    pub(super) fn handle_idle(&mut self) -> Result<(), T::Error> {
        // A queued register read/write takes priority over data chunks: command mode is how the
        // host configures the chip in the first place (set CONFIG0.SYNC etc.), and while a
        // control transaction is pending we must not start a data transfer.
        if self.pending_control.is_some() {
            return self.start_control_transaction();
        }

        // Until `configure` has driven CONFIG0.SYNC = 1, the MAC-PHY ignores transmit data
        // chunks and returns DV = 0, so running the data path would just churn the ring and the
        // SPI bus for nothing. Stay idle; frames the low-prio side enqueues wait in the bounded
        // queue (and `transmit()` starts returning None once it fills).
        if !self.sync_established {
            return Ok(());
        }

        // Every chunk needs a full receive window past the frame data so far. If a frame in
        // progress has used up the grant it is longer than the worst case it was sized for (only
        // possible for frames over `MAX_RX_FRAME`, see `MIN_FRAME_BUFFER_CAPACITY`): drop it.
        // Its remaining chunks then arrive with SV=0 on a fresh buffer and are discarded by
        // `handle_data_valid` until the next frame starts.
        if let Some(f) = self.current_receive_buffer.as_ref()
            && f.spare_capacity() < RX_CHUNK_WINDOW
        {
            warn!(
                "tc6: receive frame longer than the {}-byte receive grant - dropping it",
                MIN_FRAME_BUFFER_CAPACITY
            );
            self.current_receive_buffer = None;
            self.extra_start_buffer = None;
        }

        // do we have a receive buffer ready to fill? if not, take a worst-case grant from the
        // receive ring for the tc6 chip to fill
        if self.current_receive_buffer.is_none() {
            // Raise `rx_starved` *before* trying, so a release by the low-prio side that races
            // with a failing grant is guaranteed to see it and signal (see
            // `TC6DriverRxToken::release` for the fence pairing). Cleared again on success; the
            // worst case is one spurious signal.
            self.rx_starved.store(true, Ordering::Relaxed);
            fence(Ordering::SeqCst);
            self.current_receive_buffer = self
                .rx_producer
                .grant(RX_GRANT as u16)
                .ok()
                .map(FrameBuffer::fresh);
            if self.current_receive_buffer.is_some() {
                self.rx_starved.store(false, Ordering::Relaxed);
            }
            match self.current_receive_buffer.as_mut() {
                Some(buf) => {
                    // A stashed frame start from the previous chunk's tail (see
                    // `handle_data_valid`) goes at the front of the fresh buffer.
                    if let Some(start) = self.extra_start_buffer.take() {
                        buf.push_slice(start.as_slice());
                    }
                }
                None => {
                    // Ring full: this chunk goes out with NORX = 1 and inbound data is
                    // dropped. Keep `extra_start_buffer` (if any) so the stashed frame start is
                    // still prepended once a buffer frees up, rather than losing it here.
                    warn!("tc6: rx ring full - sending NORX, dropping inbound data this chunk");
                }
            }
        }

        if self.current_transmit_buffer.is_none() {
            // do we have a transmit buffer ready to send? if not, try to get one from the low-prio side
            self.current_transmit_buffer =
                self.tx_consumer.read().ok().map(FrameBuffer::from_record);
            self.current_transmit_buffer_cursor = 0;
        }

        // if we have a transmit buffer ready send that
        if let Some(frame) = self.current_transmit_buffer.as_mut() {
            let len = frame.as_slice()[self.current_transmit_buffer_cursor..].len();
            let mut header = tc6_header::TransmitHeader::new();
            // TC6 spec 7.3.6: DNC shall be 1 for every transmit data chunk (0 = control command).
            header = header.with_dnc(true);
            header = header.with_dv(true);

            // end valid, if current block fits the last bit of the frame,
            let ev = len <= 64;
            header = header.with_ev(ev);
            // end byte offset, if current block fits the last bit of the frame,
            // then which byte in the frame is the last byte
            // -1, because zero indexed, and the end byte offset is inclusive, so if the frame is 1 byte long, the end byte offset is 0
            let ebo: u8 = if ev { len as u8 - 1 } else { 0 };
            header = header.with_ebo(ebo);

            if self.current_transmit_buffer_cursor == 0 {
                // we have no space we can use to write a header, so we can not use the more efficient write joined
                // also this is the start of data transmission, sv = 1, swo = 0.
                header = header.with_sv(true);
                header = header.with_swo(0);
                // The 64-byte window may run past the frame's bytes (a frame shorter than one
                // block, e.g. a 42-byte ARP request) into the record's padding: transmit records
                // are committed as whole 64-byte chunks, so it stays inside the record. The chip
                // ignores bytes past `ebo`.
                let data = DMAPtr::from_slice(
                    frame.get_mut_at_index(self.current_transmit_buffer_cursor, 64),
                );

                // we can't receive any data due to some reason,(like full receive ring)
                if self.current_receive_buffer.is_none() {
                    header = header.with_norx(true)
                }

                let result = if let Some(f) = self.current_receive_buffer.as_mut() {
                    // The chip writes past the frame data so far; the footer returned then says
                    // how much of it is frame data (`add_len` in `handle_data_valid`).
                    DMAPtr::from_slice(f.get_mut_at_end(68))
                } else {
                    DMAPtr::from_slice(&mut self.scratch_buffer)
                };
                header = header.with_correct_parity();
                let header_raw: u32 = header.raw();
                trace!(
                    "tc6: tx first chunk (frame len={}, ev={}, ebo={}, norx={})",
                    len,
                    ev,
                    ebo,
                    self.current_receive_buffer.is_none()
                );
                self.interface.begin_send_block(header_raw, data, result)?;
                self.driver_state = TC6DriverState::WaitingForTransmitComplete;
            } else {
                // Continuation block: the 4 frame bytes just before the cursor were already
                // sent in the previous block, so we can borrow them to hold this chunk's
                // header and send header + 64 data bytes as one joined transfer. `header`
                // (dnc/dv/ev/ebo) is already set correctly above; a continuation block is
                // never a frame start, so sv/swo stay 0.
                let cursor = self.current_transmit_buffer_cursor;
                let header = header.with_correct_parity();

                // stash the real bytes we're about to overwrite so the frame can be restored
                // once this transfer completes (see handle_transmit_complete)
                self.scratch_header
                    .copy_from_slice(&frame.as_slice()[cursor - 4..cursor]);
                frame.as_mut_slice()[cursor - 4..cursor]
                    .copy_from_slice(&header.raw().to_be_bytes());

                // The window is [cursor-4, cursor+64); on the final (partial) block its tail
                // runs past the frame data into the record's chunk padding - the chip ignores
                // those bytes because ebo marks the last valid one.
                let data = DMAPtr::from_slice(frame.get_mut_at_index(cursor - 4, 68));
                let result = if let Some(f) = self.current_receive_buffer.as_mut() {
                    // The chip writes past the frame data so far; the footer returned then says
                    // how much of it is frame data (`add_len` in `handle_data_valid`).
                    DMAPtr::from_slice(f.get_mut_at_end(68))
                } else {
                    DMAPtr::from_slice(&mut self.scratch_buffer)
                };
                trace!(
                    "tc6: tx continuation chunk at cursor {} (ev={})",
                    cursor, ev
                );
                self.interface.begin_send_joined_block(data, result)?;
                self.driver_state = TC6DriverState::WaitingForTransmitComplete;
            }
        } else if let Some(f) = self.current_receive_buffer.as_mut() {
            // irq fired, we have data to be read
            trace!("tc6: rx-only chunk (nothing queued to transmit)");
            let mut header = tc6_header::TransmitHeader::new();
            // still a data chunk (DNC = 1), we just have nothing to send, so dv = 0
            header = header.with_dnc(true);
            header = header.with_dv(false);
            header = header.with_correct_parity();
            self.scratch_buffer[0..4].copy_from_slice(&header.raw().to_be_bytes());
            let data = DMAPtr::from_slice(&mut self.scratch_buffer);
            // The footer returned says how much of this window is frame data.
            let result = DMAPtr::from_slice(f.get_mut_at_end(68));
            self.interface.begin_send_joined_block(data, result)?;
            self.driver_state = TC6DriverState::WaitingForTransmitComplete;
        } else {
            // Nothing queued to transmit and the receive ring is full (no buffer to point
            // the chip at). Don't churn the bus with NORX polls: the MAC-PHY keeps any pending
            // receive data and holds IRQn asserted, so we retry on the next interrupt or once the
            // low-priority side frees a buffer. Staying `Idle` lets `on_interrupt` break out.
            trace!("tc6: handle_idle - nothing to transmit and rx ring full, deferring");
        }
        Ok(())
    }
}
