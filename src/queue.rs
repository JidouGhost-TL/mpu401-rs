//! Fixed-capacity, zero-allocation FIFO ring buffers for `no_std` hardware queues.

/// Fixed-capacity FIFO queue of bytes (`u8`), requiring no heap allocation.
#[derive(Clone, Debug)]
pub struct ByteQueue<const N: usize> {
    buf: [u8; N],
    head: usize,
    tail: usize,
    len: usize,
    overflow_count: u32,
}

impl<const N: usize> Default for ByteQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> ByteQueue<N> {
    /// Creates an empty byte queue.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            head: 0,
            tail: 0,
            len: 0,
            overflow_count: 0,
        }
    }

    /// Removes all queued bytes and resets the overflow counter.
    pub fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
        self.len = 0;
        self.overflow_count = 0;
    }

    /// Returns the number of bytes currently queued.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns the maximum capacity of the queue.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Returns `true` if no bytes are queued.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns `true` if the queue is at full capacity.
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.len == N
    }

    /// Returns the number of bytes dropped due to queue overflow since the last [`clear`](Self::clear).
    #[must_use]
    pub const fn overflow_count(&self) -> u32 {
        self.overflow_count
    }

    /// Pushes a byte onto the back of the queue.
    ///
    /// Returns `true` on success, or `false` (incrementing `overflow_count`) if the queue is full
    /// or has zero capacity.
    pub fn push(&mut self, byte: u8) -> bool {
        if N == 0 || self.len >= N {
            self.overflow_count = self.overflow_count.saturating_add(1);
            return false;
        }
        self.buf[self.tail] = byte;
        self.tail += 1;
        if self.tail == N {
            self.tail = 0;
        }
        self.len += 1;
        true
    }

    /// Pops the oldest byte from the front of the queue, or returns `None` if empty.
    pub fn pop(&mut self) -> Option<u8> {
        if N == 0 || self.len == 0 {
            return None;
        }
        let byte = self.buf[self.head];
        self.head += 1;
        if self.head == N {
            self.head = 0;
        }
        self.len -= 1;
        Some(byte)
    }

    /// Peeks at the oldest byte without removing it.
    #[must_use]
    pub const fn peek(&self) -> Option<u8> {
        if N == 0 || self.len == 0 {
            None
        } else {
            Some(self.buf[self.head])
        }
    }
}

/// Fixed-capacity FIFO queue of arbitrary `Copy`/`Clone` items, requiring no heap allocation.
#[derive(Clone, Debug)]
pub struct RingQueue<T, const N: usize> {
    buf: [Option<T>; N],
    head: usize,
    tail: usize,
    len: usize,
    overflow_count: u32,
}

impl<T, const N: usize> Default for RingQueue<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize> RingQueue<T, N> {
    const EMPTY_SLOT: Option<T> = None;

    /// Creates an empty ring queue.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [Self::EMPTY_SLOT; N],
            head: 0,
            tail: 0,
            len: 0,
            overflow_count: 0,
        }
    }

    /// Removes all items and resets the overflow counter.
    pub fn clear(&mut self) {
        for slot in &mut self.buf {
            *slot = None;
        }
        self.head = 0;
        self.tail = 0;
        self.len = 0;
        self.overflow_count = 0;
    }

    /// Returns the number of items currently queued.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns the maximum capacity of the queue.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Returns `true` if no items are queued.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns `true` if the queue is at full capacity.
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.len == N
    }

    /// Returns the number of items dropped due to overflow since the last [`clear`](Self::clear).
    #[must_use]
    pub const fn overflow_count(&self) -> u32 {
        self.overflow_count
    }

    /// Records `count` overflow events without mutating queued entries.
    pub(crate) fn record_overflow(&mut self, count: u32) {
        self.overflow_count = self.overflow_count.saturating_add(count);
    }

    /// Pushes an item onto the back of the queue.
    ///
    /// Returns `true` on success, or `false` if the queue is full or has zero capacity.
    pub fn push(&mut self, item: T) -> bool {
        if N == 0 || self.len >= N {
            self.overflow_count = self.overflow_count.saturating_add(1);
            return false;
        }
        self.buf[self.tail] = Some(item);
        self.tail += 1;
        if self.tail == N {
            self.tail = 0;
        }
        self.len += 1;
        true
    }

    /// Pops the oldest item from the front of the queue, or returns `None` if empty.
    pub fn pop(&mut self) -> Option<T> {
        if N == 0 || self.len == 0 {
            return None;
        }
        let item = self.buf[self.head].take();
        self.head += 1;
        if self.head == N {
            self.head = 0;
        }
        self.len -= 1;
        item
    }
}
