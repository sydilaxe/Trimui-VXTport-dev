// esp-native: not part of upstream. The arm64 code of the second tier, a part of class Specializer.
//
// What the operations become here and not in the x86 code: a shift that only feeds a sum or a mask is part
// of that instruction, and every operand is in a register, of which there are 21. The order is made for cores that run instructions in the order they stand in (Cortex-A53
// and the like): an operation comes as early as its operands allow, within a window, so that the wait
// for a load or a product is filled with other work.

		using Gp = asmjit::a64::Gp;
		using Mem = asmjit::a64::Mem;
		static constexpr unsigned kRegisters = 21;
		struct Location
		{
			int reg = -1, stack = -1, home = -1;	// home: a slot that holds the value
			unsigned nextUse = 0;
		};
		struct Cold
		{
			asmjit::Label entry, back;
			Gp from, to;
		};
		// An instruction, or a few.
		struct Work
		{
			enum What : uint8_t { Value, Store, StoreEram, LoadSlot } what = Value;
			enum Form : uint8_t { Plain, Shifted, Bits } form = Plain;
			Kind shift = Kind::Shl;
			uint8_t by = 0;			// Shifted, Bits: how far
			int value = -1;			// the node to compute, or the one to store
			int where = -1;			// slot, or address node
			int src[2] = {-1, -1};
		};
		asmjit::a64::Assembler* a = nullptr;
		Gp file[kRegisters];
		int holder[kRegisters];
		unsigned locked = 0;
		std::vector<Location> location;
		std::vector<std::vector<int>> uses;
		std::vector<int> owner;	// per slot: the value whose home it is
		std::vector<int> freeStack;
		int stackSize = 0;
		int now = 0;
		std::vector<Cold> cold;
		const Gp scratch = asmjit::a64::x16, scratch2 = asmjit::a64::x17;
		const Gp cores = asmjit::a64::x25, ring = asmjit::a64::x26, eram = asmjit::a64::x27, call = asmjit::a64::x28;
		const Gp shared = asmjit::a64::x24;	// the state that is not a core's
		static constexpr size_t kCores = offsetof(CoreRuntime, iramPos), kShared = offsetof(Runtime<N>, mulcoeffs);

		// A product by c as one sum with a shift: c is 2^k + 1 or 1 - 2^k.
		static int sumShift(int32_t c)
		{
			for (int k = 1; k < 8; ++k)
				if (c == (1 << k) + 1 || c == 1 - (1 << k))
					return k;
			return 0;
		}

		std::vector<Work> select(const std::vector<Item>& items)
		{
			std::vector<int> count(nodes.size()), place(nodes.size(), -1);
			std::vector<Work> list(items.size());
			for (size_t i = 0; i < items.size(); ++i)
			{
				const Item& item = items[i];
				Work& w = list[i];
				w.what = item.what == Item::Value ? Work::Value : item.what == Item::Store ? Work::Store : Work::StoreEram;
				w.value = item.value;
				w.where = item.where;
				if (w.what == Work::Value)
				{
					w.src[0] = nodes[w.value].a;
					w.src[1] = nodes[w.value].b;
					place[size_t(w.value)] = int(i);
				}
				else
				{
					w.src[0] = w.value;
					w.src[1] = w.what == Work::StoreEram ? w.where : -1;
				}
				for (int v : w.src)
					if (v >= 0)
						++count[size_t(v)];
			}
			std::vector<bool> gone(list.size());
			const auto single = [&](int v) { return v >= 0 && !isConst(v) && count[size_t(v)] == 1 && place[size_t(v)] >= 0; };
			for (Work& w : list)
			{
				if (w.what != Work::Value)
					continue;
				const Node n = nodes[w.value];
				if (n.kind != Kind::Add && n.kind != Kind::Sub && n.kind != Kind::And && n.kind != Kind::Or && n.kind != Kind::Xor)
					continue;
				if (n.kind == Kind::And && isConst(n.b) && single(n.a) && (nodes[n.a].kind == Kind::Shr || nodes[n.a].kind == Kind::Sar))
				{
					const uint32_t mask = uint32_t(valueOf(n.b));
					const Node& s = nodes[n.a];
					if (!(mask & (mask + 1)) && s.imm + width(mask) <= 32)
					{
						w.form = Work::Bits;
						w.by = uint8_t(s.imm);
						w.src[0] = s.a;
						gone[size_t(place[size_t(n.a)])] = true;
					}
					continue;
				}
				if (isConst(n.a) || isConst(n.b))
					continue;
				for (int swap = 0; swap < (n.kind == Kind::Sub ? 1 : 2); ++swap)
				{
					const int x = swap ? n.b : n.a, y = swap ? n.a : n.b;
					if (!single(y))
						continue;
					const Work& inner = list[size_t(place[size_t(y)])];
					const Node& s = nodes[y];
					if (inner.form != Work::Plain)
						continue;
					if (s.kind == Kind::Shl || s.kind == Kind::Sar || s.kind == Kind::Shr)
					{
						w.form = Work::Shifted;
						w.shift = s.kind;
						w.by = uint8_t(s.imm);
						w.src[1] = s.a;
					}
					else
						continue;
					w.src[0] = x;
					gone[size_t(place[size_t(y)])] = true;
					break;
				}
			}
			std::vector<Work> kept;
			for (size_t i = 0; i < list.size(); ++i)
				if (!gone[i])
					kept.push_back(list[i]);
			return kept;
		}
		static unsigned width(uint32_t mask)
		{
			unsigned n = 0;
			for (; mask; mask >>= 1)
				++n;
			return n;
		}

		// The order for a core that starts two instructions a cycle, in order. A value a slot holds is
		// loaded by work of its own. A slot is stored once and its old value saved then (emitStoreSlot), so
		// only the delay memory's accesses have an order among themselves.
		std::vector<Work> schedule(const std::vector<Work>& given)
		{
			static constexpr size_t kWindow = 40;
			std::vector<Work> list;
			std::vector<int> maker(nodes.size(), -1);
			for (const Work& w : given)
			{
				for (int v : w.src)
					if (v >= 0 && nodes[v].kind == Kind::Slot && maker[size_t(v)] < 0)
					{
						Work load;
						load.what = Work::LoadSlot;
						load.value = v;
						maker[size_t(v)] = int(list.size());
						list.push_back(load);
					}
				if (w.what == Work::Value)
					maker[size_t(w.value)] = int(list.size());
				list.push_back(w);
			}
			const size_t n = list.size();
			enum { Memory = 1, Product = 2 };
			struct Cost
			{
				int slots = 1, latency = 1, unit = 0;
			};
			std::vector<Cost> cost(n);
			std::vector<std::array<int, 2>> memoryOrder(n, {-1, -1});	// what a delay memory access comes after
			int lastStore = -1;
			std::vector<int> lastLoads, storeAfter;
			std::vector<std::vector<int>> after(n);	// loads a store waits for
			for (size_t i = 0; i < n; ++i)
			{
				const Work& w = list[i];
				Cost& c = cost[i];
				if (w.what == Work::LoadSlot)
					c = {1, 3, Memory};
				else if (w.what != Work::Value)
				{
					c = {isConst(w.value) && valueOf(w.value) ? 2 : 1, 1, Memory};
					if (w.what == Work::StoreEram)
					{
						memoryOrder[i][0] = lastStore;
						after[i] = lastLoads;
						lastLoads.clear();
						lastStore = int(i);
					}
				}
				else
				{
					const Node& v = nodes[w.value];
					if (w.form == Work::Shifted)
						c.latency = 2;
					else if (w.form == Work::Plain)
						switch (v.kind)
						{
						case Kind::Mul: c = isConst(v.b) && sumShift(valueOf(v.b)) ? Cost{1, 2, 0} : Cost{isConst(v.b) ? 2 : 1, 4, Product}; break;
						case Kind::Saturate: c = {3, 1, 0}; break;
						case Kind::LoadEram:
							c = {1, 3, Memory};
							memoryOrder[i][0] = lastStore;
							lastLoads.push_back(int(i));
							break;
						case Kind::LiveProduct: c = {6, 5, Product}; break;
						case Kind::TailProduct: c = {4, 5, Product}; break;
						case Kind::LiveWord: c = {4, 3, Memory}; break;
						default: break;
						}
				}
			}
			std::vector<int> ready(n, -1);	// the cycle the result is there; -1: not placed
			std::vector<Work> out;
			out.reserve(n);
			size_t first = 0;
			int cycle = 0, issued = 0, busy = 0;
			while (first < n)
			{
				bool placed = false;
				for (size_t i = first; i < std::min(n, first + kWindow) && !placed; ++i)
				{
					if (ready[i] >= 0)
						continue;
					const Work& w = list[i];
					const Cost& c = cost[i];
					if ((c.unit & busy) || (issued && issued + c.slots > 2))
						continue;
					bool can = true;
					for (int v : w.src)
						if (v >= 0 && maker[size_t(v)] >= 0)
						{
							const int r = ready[size_t(maker[size_t(v)])];
							can = can && r >= 0 && r <= cycle;
						}
					const auto passed = [&](int j) { can = can && (j < 0 || ready[size_t(j)] >= 0); };
					passed(memoryOrder[i][0]);
					for (int j : after[i])
						passed(j);
					if (!can)
						continue;
					ready[i] = cycle + (c.slots - 1) / 2 + c.latency;
					issued += c.slots;
					busy |= c.unit;
					out.push_back(w);
					placed = true;
				}
				while (first < n && ready[first] >= 0)
					++first;
				if (!placed || issued >= 2)
				{
					cycle += std::max(1, issued / 2);
					issued = busy = 0;
				}
			}
			return out;
		}

		bool usedLater(int v) const { return location[v].nextUse < uses[v].size(); }
		int nextUse(int v) const { return usedLater(v) ? uses[v][location[v].nextUse] : std::numeric_limits<int>::max(); }
		Mem slotMemory(unsigned slot) const
		{
			const int32_t offset = int32_t(slots.info[slot].offset);
			if (Slots::isRing(slot))
				return asmjit::a64::ptr(ring, offset);
			return slot < Slots::Shared ? asmjit::a64::ptr(cores, offset - int32_t(kCores)) : asmjit::a64::ptr(shared, offset - int32_t(kShared));
		}
		Mem stackMemory(int index) const { return asmjit::a64::ptr(asmjit::a64::sp, index * 4); }
		void release(int r)
		{
			location[holder[r]].reg = -1;
			holder[r] = -1;
			locked &= ~(1u << r);
		}
		int allocate()
		{
			int best = -1, distance = -1;
			for (unsigned r = 0; r < kRegisters; ++r)
			{
				if (locked & (1u << r))
					continue;
				if (holder[r] < 0)
					return int(r);
				const int v = holder[r];
				int d = nextUse(v);
				// Dropping a value memory already holds costs a load at most.
				if (location[v].home < 0 && location[v].stack < 0 && d != std::numeric_limits<int>::max())
					d -= (d - now) / 4;
				if (d > distance)
				{
					distance = d;
					best = int(r);
				}
			}
			const int v = holder[best];
			if (usedLater(v) && location[v].home < 0 && location[v].stack < 0)
			{
				int s;
				if (freeStack.empty())
					s = stackSize++;
				else
				{
					s = freeStack.back();
					freeStack.pop_back();
				}
				location[v].stack = s;
				a->str(file[best], stackMemory(s));
			}
			release(best);
			return best;
		}
		Gp bind(int r, int v)
		{
			holder[r] = v;
			location[v].reg = r;
			locked |= 1u << r;
			return file[r];
		}
		void number(const Gp& d, int32_t v) { a->mov(d, asmjit::Imm(uint32_t(v))); }
		// The register a value is in, which stays until the work is done.
		Gp in(int v)
		{
			if (isConst(v))
			{
				if (!valueOf(v))
					return asmjit::a64::wzr;
				number(scratch.w(), valueOf(v));
				return scratch.w();
			}
			if (location[v].reg < 0)
			{
				const int r = allocate();
				if (location[v].home >= 0)
				{
					const unsigned slot = unsigned(location[v].home), size = slots.info[slot].size;
					const Mem from = slotMemory(slot);
					if (size == 1)
						a->ldrb(file[r], from);
					else if (size == 2)
						a->ldrh(file[r], from);
					else
						a->ldr(file[r], from);
				}
				else
					a->ldr(file[r], stackMemory(location[v].stack));
				bind(r, v);
			}
			locked |= 1u << location[v].reg;
			return file[location[v].reg];
		}
		// The register for a result, which may be one of a source that ends here.
		Gp result(const Work& w)
		{
			for (int v : w.src)
				if (v >= 0 && !isConst(v) && location[v].reg >= 0 && !usedLater(v))
					release(location[v].reg);
			return bind(allocate(), w.value);
		}
		static asmjit::arm::Shift shiftBy(Kind k, unsigned by)
		{
			return k == Kind::Shl ? asmjit::a64::lsl(by) : k == Kind::Sar ? asmjit::a64::asr(by) : asmjit::a64::lsr(by);
		}
		template <class O, class... S>
		void combine(Kind kind, const Gp& d, const Gp& l, const O& r, const S&... s)
		{
			switch (kind)
			{
			case Kind::Add: a->add(d, l, r, s...); break;
			case Kind::Sub: a->sub(d, l, r, s...); break;
			case Kind::And: a->and_(d, l, r, s...); break;
			case Kind::Or: a->orr(d, l, r, s...); break;
			default: a->eor(d, l, r, s...); break;
			}
		}
		void addConstant(const Gp& d, const Gp& l, int32_t v)
		{
			const uint32_t m = v < 0 ? 0u - uint32_t(v) : uint32_t(v);
			if (m < 4096 || (!(m & 4095) && m < (4096u << 12)))
				v < 0 ? a->sub(d, l, asmjit::Imm(m)) : a->add(d, l, asmjit::Imm(m));
			else
			{
				number(scratch.w(), v);
				a->add(d, l, scratch.w());
			}
		}
		void emitValue(const Work& w)
		{
			const Node n = nodes[w.value];
			if (w.form == Work::Shifted)
			{
				const Gp l = in(w.src[0]), r = in(w.src[1]);
				const Gp d = result(w);
				combine(n.kind, d, l, r, shiftBy(w.shift, w.by));
				return;
			}
			if (w.form == Work::Bits)
			{
				const Gp s = in(w.src[0]);
				const Gp d = result(w);
				a->ubfx(d, s, w.by, width(uint32_t(valueOf(n.b))));
				return;
			}
			switch (n.kind)
			{
			case Kind::Add:
			case Kind::And:
			case Kind::Or:
			case Kind::Xor:
			{
				const Gp l = in(n.a);
				if (!isConst(n.b))
				{
					const Gp r = in(n.b);
					const Gp d = result(w);
					combine(n.kind, d, l, r);
					return;
				}
				const int32_t v = valueOf(n.b);
				const Gp d = result(w);
				if (n.kind == Kind::Add)
					addConstant(d, l, v);
				else if (n.kind == Kind::Xor && v == -1)
					(a->mvn)(d, l);
				else if (asmjit::a64::Utils::isLogicalImm(uint32_t(v), 32))
					combine(n.kind, d, l, asmjit::Imm(uint32_t(v)));
				else
				{
					number(scratch.w(), v);
					combine(n.kind, d, l, scratch.w());
				}
				return;
			}
			case Kind::Sub:
			{
				const Gp l = in(n.a), r = in(n.b);
				const Gp d = result(w);
				a->sub(d, l, r);
				return;
			}
			case Kind::Mul:
			{
				const Gp l = in(n.a);
				if (isConst(n.b))
				{
					const int32_t c = valueOf(n.b);
					const int k = sumShift(c);
					if (!k)
						number(scratch.w(), c);
					const Gp d = result(w);
					if (!k)
						a->mul(d, l, scratch.w());
					else if (c > 0)
						a->add(d, l, l, asmjit::a64::lsl(k));
					else
						a->sub(d, l, l, asmjit::a64::lsl(k));
					return;
				}
				const Gp r = in(n.b);
				const Gp d = result(w);
				a->mul(d, l, r);
				return;
			}
			case Kind::Shl:
			case Kind::Sar:
			case Kind::Shr:
			{
				const Gp s = in(n.a);
				const Gp d = result(w);
				if (n.kind == Kind::Shl)
					a->lsl(d, s, n.imm);
				else if (n.kind == Kind::Sar)
					a->asr(d, s, n.imm);
				else
					a->lsr(d, s, n.imm);
				return;
			}
			case Kind::Extend:
			{
				const Gp s = in(n.a);
				const Gp d = result(w);
				a->sbfx(d, s, 0, n.imm);
				return;
			}
			case Kind::Saturate:
			{
				const Gp s = in(n.a);
				const Gp d = bind(allocate(), w.value);	// not s, which the other way needs
				Cold c{a->newLabel(), a->newLabel(), s, d};
				a->sbfx(d, s, 0, 24);
				a->cmp(d, s);
				a->b(asmjit::arm::CondCode::kNE, c.entry);
				a->bind(c.back);
				cold.push_back(c);
				return;
			}
			case Kind::LoadEram:
			{
				const Mem from = eramMemory(n.a);
				const Gp d = result(w);
				a->ldr(d, from);
				return;
			}
			case Kind::LiveProduct:
			{
				const Gp s = in(n.a);
				a->mov(scratch2, asmjit::Imm(n.imm));
				a->ldrsh(scratch2.w(), asmjit::a64::ptr(scratch2));
				a->smull(scratch2, s, scratch2.w());
				const Gp d = result(w);
				a->asr(d.x(), scratch2, 7);	// only the low half is ever read
				return;
			}
			case Kind::LiveWord:
			{
				a->mov(scratch2, asmjit::Imm(n.imm));
				const Gp d = result(w);
				a->ldr(d, asmjit::a64::ptr(scratch2));
				return;
			}
			case Kind::TailProduct:
			{
				const Gp s = in(n.a);
				a->ldr(scratch2, asmjit::a64::ptr(call, int32_t(offsetof(SpecFrame, tail) + size_t(n.imm) * 8)));
				a->sxtw(scratch, s);
				a->mul(scratch, scratch, scratch2);
				const Gp d = result(w);
				a->asr(d.x(), scratch, 7);
				return;
			}
			case Kind::Const:
			case Kind::Slot: return;
			}
		}
		Mem eramMemory(int address)
		{
			if (!isConst(address))
				return asmjit::a64::ptr(eram, in(address), asmjit::a64::uxtw(2));
			const uint32_t offset = uint32_t(valueOf(address)) * 4;
			if (offset < 16384)
				return asmjit::a64::ptr(eram, int32_t(offset));
			number(scratch2.w(), valueOf(address));
			return asmjit::a64::ptr(eram, scratch2.w(), asmjit::a64::uxtw(2));
		}
		void emitStoreSlot(unsigned slot, int v)
		{
			const Gp r = in(v);
			const int displaced = owner[slot];
			if (displaced >= 0 && displaced != v)
			{
				if (usedLater(displaced))
					in(displaced);
				location[displaced].home = -1;
				owner[slot] = -1;
			}
			const Mem to = slotMemory(slot);
			const unsigned size = slots.info[slot].size;
			if (size == 1)
				a->strb(r, to);
			else if (size == 2)
				a->strh(r, to);
			else
				a->str(r, to);
			if (size == 4 && !isConst(v) && location[v].home < 0)
			{
				location[v].home = int(slot);
				owner[slot] = v;
			}
		}
		void emitCycles()
		{
			const auto at = [&](size_t offset) { return asmjit::a64::ptr(shared, int32_t(offsetof(Runtime<N>, eram) - kShared + offset)); };
			const auto sum = [&](const Gp& d, int64_t v) { v < 0 ? a->sub(d, scratch, asmjit::Imm(-v)) : a->add(d, scratch, asmjit::Imm(v)); };
			a->ldr(scratch, at(offsetof(E, cycle)));
			const auto put = [&](const CycleValue& v, size_t offset)
			{
				if (!v.set)
					return;
				sum(scratch2, v.offset);
				a->str(scratch2, at(offset));
			};
			put(startNext, offsetof(E, cycleStartNext));
			put(startCurrent, offsetof(E, cycleStartCurrent));
			put(commitCycle, offsetof(E, cycleCommit));
			put(nextCommand, offsetof(E, nextCommandCycle));
			sum(scratch, cycle);
			a->str(scratch, at(offsetof(E, cycle)));
		}
		void emitBody(const std::vector<Item>& items)
		{
			const std::vector<Work> list = schedule(select(items));
			location.assign(nodes.size(), {});
			uses.assign(nodes.size(), {});
			owner.assign(Slots::Count, -1);
			std::fill(std::begin(holder), std::end(holder), -1);
			for (size_t i = 0; i < list.size(); ++i)
				for (int v : list[i].src)
					if (v >= 0 && !isConst(v) && (uses[v].empty() || uses[v].back() != int(i)))
						uses[v].push_back(int(i));
			for (size_t v = 0; v < nodes.size(); ++v)
				if (nodes[v].kind == Kind::Slot && !uses[v].empty())
				{
					location[v].home = int(nodes[v].imm);
					owner[size_t(nodes[v].imm)] = int(v);
				}
			for (now = 0; now < int(list.size()); ++now)
			{
				const Work& w = list[size_t(now)];
				locked = 0;
				for (int v : w.src)
				{
					if (v < 0 || isConst(v))
						continue;
					if (usedLater(v) && nextUse(v) == now)
						++location[v].nextUse;
					if (location[v].reg >= 0)
						locked |= 1u << location[v].reg;
				}
				if (w.what == Work::Value)
					emitValue(w);
				else if (w.what == Work::LoadSlot)
					in(w.value);
				else if (w.what == Work::Store)
					emitStoreSlot(unsigned(w.where), w.value);
				else
				{
					const Mem to = eramMemory(w.where);
					a->str(in(w.value), to);
				}
				for (int v : w.src)
				{
					if (v < 0 || isConst(v) || usedLater(v))
						continue;
					if (location[v].reg >= 0)
						release(location[v].reg);
					if (location[v].stack >= 0)
					{
						freeStack.push_back(location[v].stack);
						location[v].stack = -1;
					}
				}
			}
			emitCycles();
		}

		// The stack frame's size is known after the body and patched into the prologue.
		void emitFunction(asmjit::CodeHolder& code)
		{
			using namespace asmjit::a64;
			const std::vector<Item> list = prune();
			const Gp pool[kRegisters] = {w0, w1, w2, w3, w4, w5, w6, w7, w8, w9, w10, w11, w12, w13, w14, w15, w19, w20, w21, w22, w23};
			std::copy(std::begin(pool), std::end(pool), std::begin(file));
			Assembler assembler(&code);
			a = &assembler;
			a->stp(x29, x30, ptr_pre(sp, -96));
			a->mov(x29, sp);
			a->stp(x19, x20, ptr(sp, 16));
			a->stp(x21, x22, ptr(sp, 32));
			a->stp(x23, x24, ptr(sp, 48));
			a->stp(x25, x26, ptr(sp, 64));
			a->stp(x27, x28, ptr(sp, 80));
			const size_t subAt = a->offset();
			a->sub(sp, sp, asmjit::Imm(0));
			a->mov(call, x0);
			a->ldr(scratch, ptr(call, int32_t(offsetof(SpecFrame, runtime))));
			a->ldr(ring, ptr(call, int32_t(offsetof(SpecFrame, ring))));
			a->ldr(eram, ptr(call, int32_t(offsetof(SpecFrame, eramMemory))));
			number(scratch2.w(), int32_t(kCores));
			a->add(cores, scratch, scratch2);
			number(scratch2.w(), int32_t(kShared));
			a->add(shared, scratch, scratch2);
			cold.clear();
			freeStack.clear();
			stackSize = 0;
			emitBody(list);
			a->mov(sp, x29);
			a->ldp(x19, x20, ptr(sp, 16));
			a->ldp(x21, x22, ptr(sp, 32));
			a->ldp(x23, x24, ptr(sp, 48));
			a->ldp(x25, x26, ptr(sp, 64));
			a->ldp(x27, x28, ptr(sp, 80));
			a->ldp(x29, x30, ptr_post(sp, 96));
			a->ret(x30);
			for (const Cold& c : cold)
			{
				a->bind(c.entry);
				a->asr(c.to, c.from, 31);
				a->eor(c.to, c.to, asmjit::Imm(0x7fffff));
				a->b(c.back);
			}
			const uint32_t size = uint32_t(stackSize * 4 + 15) & ~15u;
			if (size > 4080)
				throw Unsupported();	// more than the instruction holds
			uint32_t word;
			uint8_t* const at = code.sectionById(0)->buffer().data() + subAt;
			std::memcpy(&word, at, 4);
			word |= size << 10;
			std::memcpy(at, &word, 4);
		}
