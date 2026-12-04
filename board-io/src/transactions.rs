// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_hardware_sdk::{Receipt, Transaction};
use std::{
    collections::{BTreeMap, btree_map::Entry},
    fs::File,
    io::{self, Read},
    time::Instant,
};

pub fn new_generation() -> io::Result<u64> {
    let mut random = File::open("/dev/urandom")?;
    loop {
        let mut bytes = [0; 8];
        random.read_exact(&mut bytes)?;
        let value = u64::from_ne_bytes(bytes);
        if value != 0 {
            return Ok(value);
        }
    }
}

/// Original operations remain queryable independently of the current writer.
pub struct Transactions<C, R = Receipt>(BTreeMap<Transaction, (C, Instant, R)>);

impl<C, R> Default for Transactions<C, R> {
    fn default() -> Self {
        Self(BTreeMap::new())
    }
}

impl<C: PartialEq, R> Transactions<C, R> {
    pub fn receipt_count(&self) -> usize {
        self.0.len()
    }

    pub fn previous(
        &self,
        tx: Transaction,
        command: &C,
        deadline: Instant,
    ) -> io::Result<Option<&R>> {
        match self.0.get(&tx) {
            None => Ok(None),
            Some((original, until, receipt)) if original == command && *until == deadline => {
                Ok(Some(receipt))
            }
            Some(_) => Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "operation number already binds different content",
            )),
        }
    }

    pub fn record(&mut self, tx: Transaction, command: C, deadline: Instant, receipt: R) {
        assert!(self.0.insert(tx, (command, deadline, receipt)).is_none());
    }
    pub fn query(&self, tx: Transaction) -> Option<&R> {
        self.0.get(&tx).map(|r| &r.2)
    }
    pub fn remove_if(
        &mut self,
        tx: Transaction,
        check: impl FnOnce(&C, Instant, &R) -> io::Result<()>,
    ) -> io::Result<()> {
        let Entry::Occupied(record) = self.0.entry(tx) else {
            return Err(io::ErrorKind::NotFound.into());
        };
        let (command, deadline, receipt) = record.get();
        check(command, *deadline, receipt)?;
        record.remove();
        Ok(())
    }

    pub fn command_and_receipt(&mut self, tx: Transaction) -> Option<(&C, &mut R)> {
        self.0
            .get_mut(&tx)
            .map(|(command, _, receipt)| (&*command, receipt))
    }
}
