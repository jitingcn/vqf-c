module

import Mathlib.Tactic.Linarith
import Mathlib.Tactic.Ring

public section

/- Exact-arithmetic model. Multiplication uses significands of width 53 and 24.
   Division is measured in units of the binary32 output binade. -/
namespace VQF
set_option maxHeartbeats 1000000

def inc (q r d : ℕ) : ℕ :=
  q + if 2*r > d ∨ (2*r = d ∧ q%2 = 1) then 1 else 0

def rne (n d : ℕ) : ℕ := inc (n/d) (n%d) d

theorem rounded (n d : ℕ) (hd : 0 < d) :
    2*n ≤ 2*rne n d*d + d ∧ 2*rne n d*d ≤ 2*n + d := by
  have h := Nat.div_add_mod n d
  have w := Nat.mod_lt n hd
  unfold rne inc
  split
  · have u : d ≤ 2*(n%d) := by omega
    constructor <;> nlinarith
  · have u : 2*(n%d) ≤ d := by omega
    constructor <;> nlinarith [Nat.zero_le (n%d)]

-- The C implementation keeps 23 low bits and, if necessary, shifts once more.
def splitMul (b m : ℕ) : ℕ :=
  let l := (b % 8388608) * m
  let h := (b / 8388608) * m + l / 8388608
  let r := l % 8388608
  if h < 9007199254740992 then inc h r 8388608
  else inc (h/2) (h%2*8388608 + r) 16777216

def prod (b m : ℕ) := if b*m < 75557863725914323419136 then
  rne (b*m) 8388608 else rne (b*m) 16777216

theorem split_eq (b m : ℕ) : splitMul b m = prod b m := by
  have e : b*m = 8388608*((b/8388608)*m) + (b%8388608)*m := by
    conv => lhs; rw [← Nat.div_add_mod b 8388608]
    ring
  unfold splitMul prod rne
  dsimp only
  split <;> split
  · congr 1 <;> omega
  · omega
  · omega
  · congr 1 <;> omega

-- For encoded exponents eb and ex, a normal product has biased exponent
-- eb+ex-127 or eb+ex-126 before a possible rounding carry.
def packed (b m eb ex : ℕ) :=
  (eb + ex - 128 + if b*m < 75557863725914323419136 then 0 else 1)
    * 4503599627370496 + prod b m

theorem ranges (b m eb ex : ℕ)
    (hb : 4503599627370496 ≤ b) (hb' : b < 9007199254740992)
    (hm : 8388608 ≤ m) (hm' : m < 16777216)
    (he : 200 ≤ eb) (he' : eb ≤ 1800) (hx : 1 ≤ ex) (hx' : ex ≤ 254) :
    37778931862957161709568 ≤ b*m ∧ b*m < 151115727451828646838272 ∧
    b/8388608*m + b%8388608*m/8388608 < 18446744073709551616 ∧
    b%8388608*m < 18446744073709551616 ∧
    1 ≤ eb+ex-127 ∧ eb+ex-127+3 < 2047 := by
  have lo := Nat.mul_le_mul hb hm
  have hi := Nat.mul_le_mul (Nat.le_of_lt hb') (Nat.le_of_lt hm')
  have hi' := Nat.mul_lt_mul_of_pos_right hb' (by omega : 0 < m)
  have hi'' := Nat.mul_le_mul_left 9007199254740992 (Nat.le_of_lt hm')
  have h1 := Nat.mul_le_mul (show b/8388608 ≤ 1073741824 by omega) (Nat.le_of_lt hm')
  have h2 := Nat.mul_le_mul (show b%8388608 ≤ 8388608 by omega) (Nat.le_of_lt hm')
  omega

theorem scale (b m eb ex : ℕ) (he : 200 ≤ eb) :
    packed b m (eb+1) ex = packed b m eb ex + 4503599627370496 := by
  unfold packed
  split <;> omega

-- Signed zero is separate. On normal operands, the sign XOR is unchanged.
-- Model a complete direct-form II transposed step with uninterpreted,
-- deterministic add/sub/multiply and narrowing. No associativity is used.
structure F (W Y : Type) where
  add : W → W → W
  sub : W → W → W
  mul : W → W → W
  narrow : W → Y

def step {W Y : Type} (f : F W Y) (p0 p1 p2 a0 a1 s0 s1 : W) :=
  let y := f.add p0 s0
  (f.narrow y, f.add (f.sub p1 (f.mul a0 y)) s1, f.sub p2 (f.mul a1 y))

theorem filter_eq {Y : Type} (f : F ℕ Y) (b m eb ex a0 a1 s0 s1 : ℕ)
    (he : 200 ≤ eb) :
    let z := packed b m eb ex
    step f z (packed b m (eb+1) ex) z a0 a1 s0 s1 =
    step f z (z+4503599627370496) z a0 a1 s0 s1 := by
  rw [scale b m eb ex he]

-- D has 53 bits. The numerator x has been normalized so that
-- 2^23 ≤ x*2^16/D < 2^24. RN64 has spacing 2^-29 on this binade.
def refDiv (x D : ℕ) : ℕ := rne (rne (x*35184372088832) D) 536870912

def Accept (x D q : ℕ) : Prop :=
  8388608 ≤ q ∧ q ≤ 16777216 ∧
  2*(q*(D/65536)+33554432) < 2*(x) + D/65536 ∧
  2*(x+33554432) < 2*(q*(D/65536)) + D/65536

-- Candidate generation is deliberately untrusted. Only the integer guard matters.
theorem div_eq (x D q : ℕ) (hd : 4503599627370496 ≤ D)
    (hu : D < 9007199254740992) (ok : Accept x D q) : refDiv x D = q := by
  obtain ⟨_, hq, g, k⟩ := ok
  have e : q*D = 65536*(q*(D/65536)) + q*(D%65536) := by
    conv => lhs; rw [← Nat.div_add_mod D 65536]
    ring
  have small := Nat.mul_le_mul hq (show D%65536 ≤ 65536 by omega)
  have h1 := rounded (x*35184372088832) D (by omega)
  let t := rne (x*35184372088832) D
  have h2 := rounded t 536870912 (by decide)
  have l := Nat.mul_le_mul_right D h2.1
  have r := Nat.mul_le_mul_right D h2.2
  change rne t 536870912 = q
  have left : rne t 536870912 * D ≤ q*D := by
    by_contra! ne
    have w := Nat.mul_le_mul_right D (show q+1 ≤ rne t 536870912 by
      by_contra! a
      exact (not_le.mpr ne) (Nat.mul_le_mul_right D (by omega)))
    rw [Nat.add_mul, one_mul] at w
    unfold t at *
    linarith only [Nat.zero_le (D%65536),Nat.zero_le (q*(D%65536)),h1.1,h1.2,l,r,w,e,small,hu,g,k,Nat.div_add_mod D 65536,
      Nat.mod_lt D (by decide : 0 < 65536)]
  have right : q*D ≤ rne t 536870912 * D := by
    by_contra! ne
    have w := Nat.mul_le_mul_right D (show rne t 536870912 + 1 ≤ q by
      by_contra! a
      exact (not_le.mpr ne) (Nat.mul_le_mul_right D (by omega)))
    rw [Nat.add_mul, one_mul] at w
    unfold t at *
    linarith only [Nat.zero_le (D%65536),Nat.zero_le (q*(D%65536)),h1.1,h1.2,l,r,w,e,small,hu,g,k,Nat.div_add_mod D 65536,
      Nat.mod_lt D (by decide : 0 < 65536)]
  exact Nat.eq_of_mul_eq_mul_right (by omega : 0 < D) (le_antisymm left right)

-- The guard expressions are evaluated using unsigned 64-bit integers.
theorem residual_width (x D q : ℕ) (hx : x < 2305843009213693952)
    (hu : D < 9007199254740992) (hq : q ≤ 16777216) :
    2*(q*(D/65536)+33554432)+D/65536 < 18446744073709551616 ∧
    2*(x+33554432)+D/65536 < 18446744073709551616 := by
  have h := Nat.mul_le_mul hq (show D/65536 ≤ 137438953471 by omega)
  omega

-- The numerator can be a full 53-bit warm-up sum or a widened cofactor.
theorem binade (A D : ℕ) (ha : 4503599627370496 ≤ A) (ha' : A < 9007199254740992)
    (hd : 4503599627370496 ≤ D) (hu : D < 9007199254740992) :
    let x := if A < D then A*256 else A*128
    x < 2305843009213693952 ∧ 8388608*D ≤ x*65536 ∧
    x*65536 < 16777216*D ∧ x/1073741824 < 2147483648 := by
  dsimp only
  split <;> omega

theorem prod_range (b m : ℕ) (lo : 37778931862957161709568 ≤ b*m)
    (hi : b*m < 151115727451828646838272) :
    4503599627370496 ≤ prod b m ∧ prod b m ≤ 9007199254740992 := by
  unfold prod
  split
  · have h := rounded (b*m) 8388608 (by decide)
    omega
  · have h := rounded (b*m) 16777216 (by decide)
    omega

-- Compose the split with the reference normal packing rule; signMask is
-- either zero or 2^63, applied identically to all three products.
def fastPacked (b m eb ex : ℕ) :=
  let h := b/8388608*m + b%8388608*m/8388608
  (eb+ex-128 + if h < 9007199254740992 then 0 else 1) * 4503599627370496
    + splitMul b m

theorem fast_eq (b m eb ex : ℕ) : fastPacked b m eb ex = packed b m eb ex := by
  have e : b*m = 8388608*((b/8388608)*m) + (b%8388608)*m := by
    conv => lhs; rw [← Nat.div_add_mod b 8388608]
    ring
  unfold fastPacked packed
  rw [split_eq]
  dsimp only
  split <;> split <;> omega

-- A common state contains all registers, buffers, output history and
-- control state. Each program point selects its next query from this state.
-- The common path includes warmup, exceptional cases and exact fallbacks.
inductive Query where
  | shared (value : ℕ)
  | lp (b m eb ex sign a0 a1 s0 s1 : ℕ) (he : 200 ≤ eb)
  | inv (n D q : ℕ) (hd : 4503599627370496 ≤ D) (hu : D < 9007199254740992)

abbrev Result := ℕ × ℕ × ℕ

def base (f : F ℕ ℕ) : Query → Result
  | .shared v => (v, 0, 0)
  | .lp b m eb ex sign a0 a1 s0 s1 _ =>
    let p := sign + packed b m eb ex
    step f p (sign + packed b m (eb+1) ex) p a0 a1 s0 s1
  | .inv n D _ _ _ => (refDiv n D, 0, 0)

def opt (f : F ℕ ℕ) : Query → Result
  | .shared v => (v, 0, 0)
  | .lp b m eb ex sign a0 a1 s0 s1 _ =>
    let p := sign + fastPacked b m eb ex
    step f p (p+4503599627370496) p a0 a1 s0 s1
  | .inv n D q _ _ =>
    (if 8388608 ≤ q ∧ q ≤ 16777216 ∧
        2*(q*(D/65536)+33554432) < 2*(n) + D/65536 ∧
        2*(n+33554432) < 2*(q*(D/65536)) + D/65536
     then q else refDiv n D, 0, 0)

theorem kernels (f : F ℕ ℕ) (a : Query) : base f a = opt f a := by
  cases a with
  | shared => rfl
  | lp b m eb ex sign a0 a1 s0 s1 he =>
    simp only [base, opt, fast_eq, scale b m eb ex he, Nat.add_assoc]
  | inv n D q hd hu =>
    simp only [base, opt]
    split
    · rename_i h
      rw [div_eq n D q hd hu h]
    · rfl

def run {S : Type} (ask : S → Query) (commit : S → Result → S)
    (kernel : Query → Result) (s : S) : ℕ → List S
  | 0 => [s]
  | k+1 => s :: run ask commit kernel (commit s (kernel (ask s))) k

theorem traces {S : Type} (ask : S → Query) (commit : S → Result → S)
    (f : F ℕ ℕ) (s : S) (k : ℕ) :
    run ask commit (base f) s k = run ask commit (opt f) s k := by
  rw [show base f = opt f from funext (kernels f)]
end VQF
#print axioms VQF.rounded
#print axioms VQF.split_eq
#print axioms VQF.ranges
#print axioms VQF.filter_eq
#print axioms VQF.div_eq
#print axioms VQF.residual_width
#print axioms VQF.binade
#print axioms VQF.prod_range
#print axioms VQF.fast_eq
#print axioms VQF.kernels
#print axioms VQF.traces
#print axioms VQF.scale
