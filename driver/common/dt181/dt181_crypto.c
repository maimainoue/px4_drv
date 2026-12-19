// SPDX-License-Identifier: GPL-2.0-only
/*
 * dt181_crypto.c - AES-CTR (末尾バイトだけ進める) と RSA-1024 (dt181_crypto.h)
 */

#include "dt181_crypto.h"

/* ---- AES-128 の 1 ブロック (dth11_crypto の再利用) ---- */

void dt181_aes_encrypt_block(const u8 key[16], const u8 in[16], u8 out[16])
{
	struct dth11_aes a;

	dth11_aes_set_key(&a, key);
	dth11_aes_encrypt_block(&a, in, out);
}

void dt181_aes_decrypt_block(const u8 key[16], const u8 in[16], u8 out[16])
{
	struct dth11_aes a;

	dth11_aes_set_key(&a, key);
	dth11_aes_decrypt_block(&a, in, out);
}

/* ---- AES-CTR ---- */

int dt181_ctr_init(struct dt181_ctr *c, const u8 key[16], const u8 iv[16], u32 counter_bytes)
{
	if (!counter_bytes || counter_bytes > 16)
		return -EINVAL;
	dth11_aes_set_key(&c->aes, key);
	memcpy(c->iv, iv, 16);
	c->used = 16;
	c->counter_bytes = counter_bytes;
	return 0;
}

void dt181_ctr_apply(struct dt181_ctr *c, u8 *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (c->used == 16) {
			int j;

			dth11_aes_encrypt_block(&c->aes, c->iv, c->stream);
			/* 末尾 counter_bytes バイトだけをビッグエンディアンで +1 する */
			for (j = 15; j >= 16 - (int)c->counter_bytes; j--) {
				c->iv[j]++;
				if (c->iv[j])
					break;
			}
			c->used = 0;
		}
		buf[i] ^= c->stream[c->used++];
	}
}

void dt181_ctr_counter(const struct dt181_ctr *c, u8 out[16])
{
	memcpy(out, c->iv, 16);
}

/* ---- 多倍長演算 (1024 ビット固定、リトルエンディアンの 32 ビットリム) ---- */

#define BN_LIMBS 32

static int bn_is_zero(const u32 *a, int limbs)
{
	int i;

	for (i = 0; i < limbs; i++)
		if (a[i])
			return 0;
	return 1;
}

static int bn_cmp(const u32 *a, const u32 *b, int limbs)
{
	int i;

	for (i = limbs - 1; i >= 0; i--) {
		if (a[i] != b[i])
			return a[i] > b[i] ? 1 : -1;
	}
	return 0;
}

/* r = a - b (借りは呼び出し側の前提どおりに伝播し、余分な借りは捨てる) */
static void bn_sub(u32 *r, const u32 *a, const u32 *b, int limbs)
{
	u64 borrow = 0;
	int i;

	for (i = 0; i < limbs; i++) {
		u64 t = (u64)a[i] - b[i] - borrow;

		r[i] = (u32)t;
		borrow = (t >> 63) & 1;
	}
}

static u32 bn_add(u32 *r, const u32 *a, const u32 *b, int limbs)
{
	u64 carry = 0;
	int i;

	for (i = 0; i < limbs; i++) {
		u64 t = (u64)a[i] + b[i] + carry;

		r[i] = (u32)t;
		carry = t >> 32;
	}
	return (u32)carry;
}

static u32 bn_shl1(u32 *r, const u32 *a, int limbs)
{
	u32 carry = 0;
	int i;

	for (i = 0; i < limbs; i++) {
		u32 next = a[i] >> 31;

		r[i] = (a[i] << 1) | carry;
		carry = next;
	}
	return carry;
}

static void bn_shr1(u32 *r, const u32 *a, int limbs)
{
	u32 carry = 0;
	int i;

	for (i = limbs - 1; i >= 0; i--) {
		u32 next = a[i] & 1;

		r[i] = (a[i] >> 1) | (carry << 31);
		carry = next;
	}
}

static int bn_bit(const u32 *a, int bit)
{
	return (int)((a[bit / 32] >> (bit % 32)) & 1);
}

static int bn_bitlen(const u32 *a, int limbs)
{
	int i;

	for (i = limbs - 1; i >= 0; i--) {
		if (a[i]) {
			int b = 31;

			while (!(a[i] & (1u << b)))
				b--;
			return i * 32 + b + 1;
		}
	}
	return 0;
}

/* r = (a + b) mod n (a, b < n) */
static void bn_addmod(u32 *r, const u32 *a, const u32 *b, const u32 *n, int limbs)
{
	u32 carry = bn_add(r, a, b, limbs);

	if (carry || bn_cmp(r, n, limbs) >= 0)
		bn_sub(r, r, n, limbs);
}

/* r = (2a) mod n (a < n) */
static void bn_dblmod(u32 *r, const u32 *a, const u32 *n, int limbs)
{
	u32 carry = bn_shl1(r, a, limbs);

	if (carry || bn_cmp(r, n, limbs) >= 0)
		bn_sub(r, r, n, limbs);
}

/* r = (a * b) mod n (a, b < n)。二進法で、底のビットが高い側から走査する */
static void bn_mulmod(u32 *r, const u32 *a, const u32 *b, const u32 *n, int limbs)
{
	u32 acc[BN_LIMBS] = { 0 };
	int bits = bn_bitlen(b, limbs);
	int i;

	for (i = bits - 1; i >= 0; i--) {
		bn_dblmod(acc, acc, n, limbs);
		if (bn_bit(b, i))
			bn_addmod(acc, acc, a, n, limbs);
	}
	memcpy(r, acc, limbs * sizeof(u32));
}

/* r = base^exp mod n (base < n)。指数のビットが高い側から走査する */
static void bn_modexp(u32 *r, const u32 *base, const u32 *exp, const u32 *n, int limbs)
{
	u32 acc[BN_LIMBS] = { 0 };
	int bits = bn_bitlen(exp, limbs);
	int i;

	acc[0] = 1;
	for (i = bits - 1; i >= 0; i--) {
		bn_mulmod(acc, acc, acc, n, limbs);
		if (bn_bit(exp, i))
			bn_mulmod(acc, acc, base, n, limbs);
	}
	memcpy(r, acc, limbs * sizeof(u32));
}

static void bn_from_bytes(u32 *a, const u8 *bytes, int nbytes)
{
	int i;

	memset(a, 0, BN_LIMBS * sizeof(u32));
	for (i = 0; i < nbytes; i++)
		a[i / 4] |= (u32)bytes[nbytes - 1 - i] << (8 * (i % 4));
}

static void bn_to_bytes(u8 *bytes, const u32 *a, int nbytes)
{
	int i;

	for (i = 0; i < nbytes; i++)
		bytes[nbytes - 1 - i] = (u8)(a[i / 4] >> (8 * (i % 4)));
}

/* ---- 符号つき多倍長 (拡張二進 GCD の係数用) ---- */

/* 係数は法 (1024 ビット) より大きくならないが、余裕を持って 40 リム取る */
#define SB_LIMBS 40

struct sbig {
	int neg;
	u32 mag[SB_LIMBS];
};

static void sbig_from_bn(struct sbig *s, const u32 *a)
{
	memset(s, 0, sizeof(*s));
	memcpy(s->mag, a, BN_LIMBS * sizeof(u32));
}

static int sbig_is_zero(const struct sbig *s)
{
	return bn_is_zero(s->mag, SB_LIMBS);
}

static int sbig_is_even(const struct sbig *s)
{
	return !(s->mag[0] & 1);
}

static void sbig_norm(struct sbig *s)
{
	if (sbig_is_zero(s))
		s->neg = 0;
}

/* r = a + b */
static void sbig_add(struct sbig *r, const struct sbig *a, const struct sbig *b)
{
	struct sbig t;

	if (a->neg == b->neg) {
		t.neg = a->neg;
		bn_add(t.mag, a->mag, b->mag, SB_LIMBS);
	} else if (bn_cmp(a->mag, b->mag, SB_LIMBS) >= 0) {
		t.neg = a->neg;
		bn_sub(t.mag, a->mag, b->mag, SB_LIMBS);
	} else {
		t.neg = b->neg;
		bn_sub(t.mag, b->mag, a->mag, SB_LIMBS);
	}
	sbig_norm(&t);
	*r = t;
}

static void sbig_sub(struct sbig *r, const struct sbig *a, const struct sbig *b)
{
	struct sbig nb = *b;

	nb.neg = !nb.neg;
	sbig_norm(&nb);
	sbig_add(r, a, &nb);
}

/* r = a / 2 (a が偶数のときだけ呼ぶ) */
static void sbig_halve(struct sbig *r, const struct sbig *a)
{
	struct sbig t = *a;

	bn_shr1(t.mag, a->mag, SB_LIMBS);
	sbig_norm(&t);
	*r = t;
}

/* r = (a + delta) / 2。delta は符号つきの小さい値ではなく法側の数 (bn) を符号つきで足す */
static void sbig_add_bn_halve(struct sbig *r, const struct sbig *a, const u32 *delta, int delta_neg)
{
	struct sbig d, t;

	sbig_from_bn(&d, delta);
	d.neg = delta_neg;
	sbig_add(&t, a, &d);
	sbig_halve(r, &t);
}

/*
 * e の phi(n) での逆元を拡張二進 GCD (HAC 14.61) で求める。
 * phi は偶数、e は奇数なので、先頭の 2 の共通因子の除去は起きない。
 * 戻り値 0 で *inv に 0 <= inv < phi を書く。gcd が 1 でないとき -EINVAL。
 */
static int bn_modinv(u32 *inv, const u32 *e, const u32 *phi)
{
	u32 u[BN_LIMBS], v[BN_LIMBS];
	struct sbig A, B, C, D, t;
	int guard = 0;

	memcpy(u, phi, sizeof(u));
	memcpy(v, e, sizeof(v));
	memset(&A, 0, sizeof(A));
	memset(&B, 0, sizeof(B));
	memset(&C, 0, sizeof(C));
	memset(&D, 0, sizeof(D));
	A.mag[0] = 1; /* A=1, B=0, C=0, D=1 */
	D.mag[0] = 1;

	while (!bn_is_zero(u, BN_LIMBS)) {
		if (++guard > 100000)
			return -EIO;
		while (!(u[0] & 1)) {
			bn_shr1(u, u, BN_LIMBS);
			if (sbig_is_even(&A) && sbig_is_even(&B)) {
				sbig_halve(&A, &A);
				sbig_halve(&B, &B);
			} else {
				/* A = (A + e) / 2、B = (B - phi) / 2 */
				sbig_add_bn_halve(&t, &A, e, 0);
				A = t;
				sbig_add_bn_halve(&t, &B, phi, 1);
				B = t;
			}
		}
		while (!(v[0] & 1)) {
			bn_shr1(v, v, BN_LIMBS);
			if (sbig_is_even(&C) && sbig_is_even(&D)) {
				sbig_halve(&C, &C);
				sbig_halve(&D, &D);
			} else {
				sbig_add_bn_halve(&t, &C, e, 0);
				C = t;
				sbig_add_bn_halve(&t, &D, phi, 1);
				D = t;
			}
		}
		if (bn_cmp(u, v, BN_LIMBS) >= 0) {
			bn_sub(u, u, v, BN_LIMBS);
			sbig_sub(&A, &A, &C);
			sbig_sub(&B, &B, &D);
		} else {
			bn_sub(v, v, u, BN_LIMBS);
			sbig_sub(&C, &C, &A);
			sbig_sub(&D, &D, &B);
		}
	}
	/* v が gcd。1 でなければ逆元は無い */
	if (!(v[0] == 1 && bn_is_zero(v + 1, BN_LIMBS - 1)))
		return -EINVAL;
	/* phi * C + e * D = gcd = 1 なので、D が e の逆元 (mod phi) */
	if (D.neg || bn_cmp(D.mag, phi, BN_LIMBS) >= 0) {
		/* D を [0, phi) へ寄せる。D の大きさは phi 未満に収まる前提で、
		 * はみ出す場合は加減を繰り返す (回数は小さい) */
		struct sbig p, q;

		sbig_from_bn(&p, phi);
		q = D;
		while (q.neg) {
			struct sbig s;

			sbig_add(&s, &q, &p);
			q = s;
		}
		while (bn_cmp(q.mag, phi, BN_LIMBS) >= 0) {
			struct sbig s;

			sbig_sub(&s, &q, &p);
			q = s;
		}
		D = q;
	}
	memcpy(inv, D.mag, BN_LIMBS * sizeof(u32));
	return 0;
}

/* ---- RSA ---- */

int dt181_rsa_apply(u8 out[DT181_RSA_BYTES], const u8 in[DT181_RSA_BYTES],
		    const u8 exponent[DT181_RSA_BYTES], const u8 modulus[DT181_RSA_BYTES])
{
	u32 a[BN_LIMBS], e[BN_LIMBS], n[BN_LIMBS], r[BN_LIMBS];

	bn_from_bytes(n, modulus, DT181_RSA_BYTES);
	bn_from_bytes(a, in, DT181_RSA_BYTES);
	bn_from_bytes(e, exponent, DT181_RSA_BYTES);
	/* 確認済み実装の受け付け条件: n が奇数で最上位ビットが立ち、in < n */
	if (!(n[0] & 1) || !(modulus[0] & 0x80))
		return -EINVAL;
	if (bn_cmp(a, n, BN_LIMBS) >= 0)
		return -EINVAL;
	bn_modexp(r, a, e, n, BN_LIMBS);
	bn_to_bytes(out, r, DT181_RSA_BYTES);
	return 0;
}

/* 小さい素数による試し割り用。a mod p (p は 32 ビット) */
static u32 bn_mod_u32(const u32 *a, int limbs, u32 p)
{
	u64 r = 0;
	int i;

	for (i = limbs - 1; i >= 0; i--)
		r = ((r << 32) | a[i]) % p;
	return (u32)r;
}

static const u16 small_primes[] = {
	3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83,
	89, 97, 101, 103, 107, 109, 113, 127, 131, 137, 139, 149, 151, 157, 163, 167, 173,
	179, 181, 191, 193, 197, 199, 211, 223, 227, 229, 233, 239, 241, 251,
};

/* Miller-Rabin。n は奇数で 3 より大きい前提。素数なら 1、合成数なら 0、エラーは負 */
static int bn_miller_rabin(dt181_rand_fn rand_fn, void *rand_priv, const u32 *n, int limbs)
{
	u32 d[BN_LIMBS], x[BN_LIMBS], a[BN_LIMBS], nm1[BN_LIMBS], one[BN_LIMBS] = { 0 };
	u8 bytes[DT181_RSA_BYTES];
	int s = 0, round, i, bits;

	one[0] = 1;
	bn_sub(nm1, n, one, limbs);
	memcpy(d, nm1, limbs * sizeof(u32));
	while (!(d[0] & 1)) {
		bn_shr1(d, d, limbs);
		s++;
	}
	bits = bn_bitlen(n, limbs);
	for (round = 0; round < 12; round++) {
		int tries;

		/* 底 a を [2, n-2] から rand で引く */
		for (tries = 0; tries < 64; tries++) {
			int rc = rand_fn(rand_priv, bytes, (bits + 7) / 8);

			if (rc)
				return rc;
			bn_from_bytes(a, bytes, (bits + 7) / 8);
			/* ビット長に合わせて余分な上位ビットを落とす */
			for (i = bits; i < limbs * 32; i++)
				a[i / 32] &= ~(1u << (i % 32));
			if (bn_cmp(a, one, limbs) > 0 && bn_cmp(a, nm1, limbs) < 0)
				break;
		}
		if (tries == 64)
			return -EIO;
		bn_modexp(x, a, d, n, limbs);
		if (bn_cmp(x, one, limbs) == 0 || bn_cmp(x, nm1, limbs) == 0)
			continue;
		for (i = 1; i < s; i++) {
			bn_mulmod(x, x, x, n, limbs);
			if (bn_cmp(x, nm1, limbs) == 0)
				break;
		}
		if (i == s)
			return 0; /* 合成数 */
	}
	return 1;
}

/* 512 ビット素数を 1 つ作る (16 リム)。cand は 64 バイトのビッグエンディアン作業領域 */
static int rsa_prime(dt181_rand_fn rand_fn, void *rand_priv, u32 *prime)
{
	u8 cand[64];
	size_t i;

	for (;;) {
		int rc = rand_fn(rand_priv, cand, sizeof(cand));
		u32 n[BN_LIMBS] = { 0 };
		int pr;

		if (rc)
			return rc;
		cand[0] |= 0xc0; /* 積が必ず 1024 ビットに届くよう最上位 2 ビットを立てる */
		cand[63] |= 0x01;
		bn_from_bytes(n, cand, sizeof(cand));
		/* 65537 で割って 1 余る候補は e と相性が悪いので捨てる */
		if (bn_mod_u32(n, 16, DT181_RSA_EXPONENT) == 1)
			continue;
		for (i = 0; i < sizeof(small_primes) / sizeof(small_primes[0]); i++)
			if (bn_mod_u32(n, 16, small_primes[i]) == 0)
				break;
		if (i < sizeof(small_primes) / sizeof(small_primes[0]))
			continue;
		pr = bn_miller_rabin(rand_fn, rand_priv, n, 16);
		if (pr < 0)
			return pr;
		if (!pr)
			continue;
		memcpy(prime, n, 16 * sizeof(u32));
		return 0;
	}
}

int dt181_rsa_generate(dt181_rand_fn rand_fn, void *rand_priv,
		       u8 modulus[DT181_RSA_BYTES], u8 priv[DT181_RSA_BYTES])
{
	u32 one[BN_LIMBS] = { 0 };

	one[0] = 1;
	for (;;) {
		u32 p[BN_LIMBS] = { 0 }, q[BN_LIMBS] = { 0 };
		u32 n[BN_LIMBS], pm1[BN_LIMBS], qm1[BN_LIMBS], phi[BN_LIMBS], e[BN_LIMBS] = { 0 }, d[BN_LIMBS];
		int rc;

		rc = rsa_prime(rand_fn, rand_priv, p);
		if (rc)
			return rc;
		rc = rsa_prime(rand_fn, rand_priv, q);
		if (rc)
			return rc;
		if (!memcmp(p, q, 16 * sizeof(u32)))
			continue;
		/* n = p * q (各 512 ビットなので積は 32 リムに収まる) */
		{
			u64 carry = 0;
			int i, j;

			memset(n, 0, sizeof(n));
			for (i = 0; i < 16; i++) {
				carry = 0;
				for (j = 0; j < 16; j++) {
					u64 t = (u64)p[i] * q[j] + n[i + j] + carry;

					n[i + j] = (u32)t;
					carry = t >> 32;
				}
				n[i + 16] = (u32)carry;
			}
			(void)carry;
		}
		bn_sub(pm1, p, one, BN_LIMBS);
		bn_sub(qm1, q, one, BN_LIMBS);
		/* phi = (p-1)(q-1)。各 512 ビット未満なので積は 32 リムに収まる */
		{
			int i, j;

			memset(phi, 0, sizeof(phi));
			for (i = 0; i < 16; i++) {
				u64 carry = 0;

				for (j = 0; j < 16; j++) {
					u64 t = (u64)pm1[i] * qm1[j] + phi[i + j] + carry;

					phi[i + j] = (u32)t;
					carry = t >> 32;
				}
				phi[i + 16] = (u32)carry;
			}
		}
		e[0] = DT181_RSA_EXPONENT;
		rc = bn_modinv(d, e, phi);
		if (rc)
			continue; /* e と phi が互いに素でない組み合わせは作り直す */
		bn_to_bytes(modulus, n, DT181_RSA_BYTES);
		bn_to_bytes(priv, d, DT181_RSA_BYTES);
		return 0;
	}
}
