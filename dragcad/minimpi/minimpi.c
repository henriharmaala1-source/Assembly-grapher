// A small MPI for one computer: the part of MPI that OpenFOAM uses, over shared memory. Replaces msmpi.dll, so nothing has to be installed.
// The launcher starts N copies of the program with MINIMPI_SIZE, MINIMPI_RANK and MINIMPI_NAME set. Without them it is a single process.
// Every ordered pair of processes has one ring buffer. Messages are pushed into it in order; whoever waits also empties its own incoming rings.
#define MSMPI_NO_SAL
#define MSMPI_NO_DEPRECATE_20
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "mpi.h"
#define OK MPI_SUCCESS
#define MAXP 64
typedef struct { volatile int64_t head; char p1[56]; volatile int64_t tail; char p2[56]; } ring;
typedef struct { int32_t kind, ctx, tag, src; int64_t len, id; } head;                     // kind 1 data, 2 data that wants an acknowledgement, 3 acknowledgement
typedef struct req { int kind, done, persist, ctx, src, dst, tag; char *buf; int64_t len, got, sent; int hsent, sync; int64_t id; MPI_Status st; struct req *next; int sub[2*MAXP], ns, stage, comm, used, freed; char *own; } req;
typedef struct msg { head h; char *d; int64_t got; req *into; struct msg *next; } msg;
static struct { int n, me, up, fin; ring *r; char *mem; int64_t cap; } W = {1, 0, 0, 0, 0, 0, 0};
typedef struct { int ctx, n, me, used, seq; int g[MAXP]; } comm;
static comm C[256]; static int nextctx = 10; typedef struct { int n, used; int g[MAXP]; } group; static group G[256];
static struct { int size, base, count; char name[64]; } T[64]; static int nT;
static req **R; static int nR, capR; static req *qh[MAXP], *qt[MAXP], *posted, *postedT; static msg *unexp, *unexpT, *part[MAXP]; static head ph[MAXP]; static int phn[MAXP]; static int64_t nid = 1; static req *acks;
static void die(const char *f) { fprintf(stderr, "minimpi: %s is not supported\n", f); fflush(stderr); ExitProcess(99); }
static int tsize(MPI_Datatype t) { if ((t&0xffff0000) == 0x4c000000) return (t>>8)&0xff; if ((t&0xff000000) == 0x5c000000) return T[t&63].size; if (t == MPI_DOUBLE_INT) return 16; if (t == MPI_FLOAT_INT || t == MPI_LONG_INT) return 8; return 1; }
static comm *cm(MPI_Comm c) { return C+(c == MPI_COMM_WORLD ? 0 : c == MPI_COMM_SELF ? 1 : (c&255)); }
static MPI_Comm hc(int i) { return i == 0 ? MPI_COMM_WORLD : i == 1 ? MPI_COMM_SELF : (MPI_Comm)(0x44000000|i); }
static ring *RG(int s, int d) { return W.r+s*W.n+d; } static char *RM(int s, int d) { return W.mem+(s*(int64_t)W.n+d)*W.cap; }
static int64_t rput(int d, const char *b, int64_t n) { ring *r = RG(W.me, d); int64_t t = r->tail, f = W.cap-(t-r->head); if (n > f) n = f; if (n <= 0) return 0; MemoryBarrier(); int64_t o = t%W.cap, a = W.cap-o; char *m = RM(W.me, d); if (n <= a) memcpy(m+o, b, n); else { memcpy(m+o, b, a); memcpy(m, b+a, n-a); } MemoryBarrier(); r->tail = t+n; return n; }
static int64_t rget(int s, char *b, int64_t n) { ring *r = RG(s, W.me); int64_t h = r->head, f = r->tail-h; if (n > f) n = f; if (n <= 0) return 0; MemoryBarrier(); int64_t o = h%W.cap, a = W.cap-o; char *m = RM(s, W.me); if (b) { if (n <= a) memcpy(b, m+o, n); else { memcpy(b, m+o, a); memcpy(b+a, m, n-a); } } MemoryBarrier(); r->head = h+n; return n; }
static int newreq(req **o) { int i; static int hint; for (i = 0; i < nR; i++) { int j = (hint+i)%nR; if (!R[j]->used) { i = j; goto got; } } if (nR == capR) { capR = capR ? 2*capR : 256; R = realloc(R, capR*sizeof *R); } i = nR++; R[i] = malloc(sizeof(req)); got: hint = i+1; memset(R[i], 0, offsetof(req, sub)); R[i]->ns = R[i]->stage = R[i]->comm = R[i]->freed = 0; R[i]->own = 0; R[i]->used = 1; *o = R[i]; return i; }
static MPI_Request hr(int i) { return (MPI_Request)(0x6c000000|i); }
static void push(int d, req *r) { r->next = 0; if (qt[d]) qt[d]->next = r; else qh[d] = r; qt[d] = r; }
static void ack(int d, int64_t id) { req *r; newreq(&r); r->kind = 3; r->dst = d; r->id = id; r->freed = 1; push(d, r); }
static void finish(msg *m, req *r) { r->st.MPI_SOURCE = m->h.src; r->st.MPI_TAG = m->h.tag; r->st.MPI_ERROR = 0; r->got = m->h.len; r->st.internal[0] = (int)m->h.len; r->st.internal[1] = (int)(m->h.len>>32); r->done = 1; }
static int fits(req *r, head *h) { return r->ctx == h->ctx && (r->src == MPI_ANY_SOURCE || r->src == h->src) && (r->tag == MPI_ANY_TAG || r->tag == h->tag); }
static req *match(head *h) { for (req *p = 0, *r = posted; r; p = r, r = r->next) if (fits(r, h)) { if (p) p->next = r->next; else posted = r->next; if (postedT == r) postedT = p; if (h->len > r->len) { fprintf(stderr, "minimpi: message longer than its buffer (%lld > %lld)\n", (long long)h->len, (long long)r->len); ExitProcess(98); } return r; } return 0; }
static int progress(void) {
  int did = 0;
  for (int s = 0; s < W.n; s++) for (;;) { msg *m = part[s];                               // incoming
    if (!m) { if (!phn[s] && RG(s, W.me)->tail == RG(s, W.me)->head) break; int64_t k = rget(s, (char *)&ph[s]+phn[s], sizeof(head)-phn[s]); phn[s] += (int)k; if (phn[s] < (int)sizeof(head)) break; phn[s] = 0; did = 1; head h = ph[s];
      if (h.kind == 3) { for (req **p = &acks; *p; p = &(*p)->next) if ((*p)->id == h.id) { (*p)->done = 1; *p = (*p)->next; break; } continue; }
      m = calloc(1, sizeof *m); m->h = h; m->into = match(&h); m->d = m->into ? m->into->buf : (h.len ? malloc(h.len) : 0); part[s] = m; if (!m->into) { m->next = 0; if (unexpT) unexpT->next = m; else unexp = m; unexpT = m; } else if (h.kind == 2) ack(s, h.id); }
    if (m->got < m->h.len) { int64_t k = rget(s, m->d+m->got, m->h.len-m->got); if (!k) break; m->got += k; did = 1; if (m->got < m->h.len) break; }
    part[s] = 0; if (m->into) { finish(m, m->into); free(m); } else m->got = m->h.len; }
  for (int d = 0; d < W.n; d++) while (qh[d]) { req *r = qh[d];                            // outgoing
    if (!r->hsent) { ring *q = RG(W.me, d); if (W.cap-(q->tail-q->head) < (int64_t)sizeof(head)) break; head h = {r->kind == 3 ? 3 : r->sync ? 2 : 1, r->ctx, r->tag, r->src, r->len, r->id}; rput(d, (char *)&h, sizeof h); r->hsent = 1; did = 1; }
    if (r->sent < r->len) { int64_t k = rput(d, r->buf+r->sent, r->len-r->sent); r->sent += k; if (k) did = 1; if (r->sent < r->len) break; }
    qh[d] = r->next; if (!qh[d]) qt[d] = 0; if (r->sync) { r->next = acks; acks = r; } else { r->done = 1; if (r->freed) { free(r->own); r->used = 0; } } }
  return did;
}
static int isend(const void *b, int64_t len, int dst, int tag, int ctx, int src, int sync, req **o) { req *r; int i = newreq(&r); r->kind = 1; r->buf = (char *)b; r->len = len; r->dst = dst; r->tag = tag; r->ctx = ctx; r->src = src; r->sync = sync; r->id = nid++; push(dst, r); if (o) *o = r; return i; }
static int irecv(void *b, int64_t len, int src, int tag, int ctx, req **o) {              // src is a rank in the communicator (ctx separates communicators)
  req *r; int i = newreq(&r); r->kind = 2; r->buf = b; r->len = len; r->src = src; r->tag = tag; r->ctx = ctx; if (o) *o = r;
  for (msg *p = 0, *m = unexp; m; p = m, m = m->next) if (fits(r, &m->h)) { while (m->got < m->h.len) if (!progress()) YieldProcessor(); if (m->h.len > len) { fprintf(stderr, "minimpi: message longer than its buffer\n"); ExitProcess(98); }
      p = 0; for (msg *q = unexp; q != m; q = q->next) p = q; if (p) p->next = m->next; else unexp = m->next; if (unexpT == m) unexpT = p; if (m->h.len) memcpy(b, m->d, m->h.len); finish(m, r); if (m->h.kind == 2) { int w = -1; for (int c = 0; c < 256; c++) if (C[c].used && (C[c].ctx == ctx || C[c].ctx+1 == ctx)) { w = C[c].g[m->h.src]; break; } ack(w, m->h.id); } free(m->d); free(m); return i; }
  r->next = 0; if (postedT) postedT->next = r; else posted = r; postedT = r; return i; }
static int barstep(req *r);
static int isdone(req *r) { if (r->kind == 4 && !r->done) barstep(r); return r->done; }
static void spin(int *k) { if (progress()) { *k = 0; return; } if (++*k < 200) YieldProcessor(); else if (*k < 2000) SwitchToThread(); else if (*k%64 == 0) Sleep(1); else SwitchToThread(); }
static void waitr(int i) { int k = 0; while (!isdone(R[i])) spin(&k); }
static void put(int i, MPI_Status *s) { req *r = R[i]; if (s && s != MPI_STATUS_IGNORE) { if (r->kind == 2) *s = r->st; else { memset(s, 0, sizeof *s); s->MPI_SOURCE = r->src; s->MPI_TAG = r->tag; } } r->used = 0; }
static void ssend(const void *b, int64_t n, comm *c, int d, int tag) { int i = isend(b, n, c->g[d], tag, c->ctx+1, c->me, 0, 0); waitr(i); R[i]->used = 0; }
static void rrecv(void *b, int64_t n, comm *c, int s, int tag) { int i = irecv(b, n, s, tag, c->ctx+1, 0); waitr(i); R[i]->used = 0; }
static int barstep(req *r) { comm *c = C+r->comm; for (int i = 0; i < r->ns; i++) if (r->sub[i] >= 0) { if (!R[r->sub[i]]->done) return 0; R[r->sub[i]]->used = 0; r->sub[i] = -1; }
  if (r->stage == 0) { r->stage = 1; r->ns = 0; if (c->me == 0) for (int d = 1; d < c->n; d++) r->sub[r->ns++] = isend(0, 0, c->g[d], r->tag, c->ctx+1, 0, 0, 0); else r->sub[r->ns++] = irecv(0, 0, 0, r->tag, c->ctx+1, 0); return barstep(r); } r->done = 1; return 1; }
#define API __declspec(dllexport) int MPIAPI
API MPI_Initialized(int *f) { *f = W.up; return OK; }  API MPI_Finalized(int *f) { *f = W.fin; return OK; }  API MPI_Query_thread(int *p) { *p = MPI_THREAD_SINGLE; return OK; }
API MPI_Init_thread(const int *ac, char ***av, int need, int *prov) { (void)ac; (void)av; (void)need; char b[256]; if (GetEnvironmentVariableA("MINIMPI_SIZE", b, 256)) { W.n = atoi(b); if (GetEnvironmentVariableA("MINIMPI_RANK", b, 256)) W.me = atoi(b); }
  if (W.n < 1 || W.n > MAXP) die("this many processes"); W.cap = W.n <= 8 ? 1<<20 : W.n <= 16 ? 1<<18 : 1<<16; int64_t rs = sizeof(ring)*W.n*W.n, sz = rs+W.cap*W.n*W.n; b[0] = 0; GetEnvironmentVariableA("MINIMPI_NAME", b, 256);
  if (W.n == 1) W.r = calloc(1, sz); else { HANDLE h = CreateFileMappingA(INVALID_HANDLE_VALUE, 0, PAGE_READWRITE, (DWORD)(sz>>32), (DWORD)sz, b); W.r = h ? MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, 0) : 0; } if (!W.r) { fprintf(stderr, "minimpi: no shared memory (%lu)\n", GetLastError()); ExitProcess(97); } W.mem = (char *)W.r+rs;
  C[0].used = C[1].used = 1; C[0].ctx = 2; C[0].n = W.n; C[0].me = W.me; for (int i = 0; i < W.n; i++) C[0].g[i] = i; C[1].ctx = 4; C[1].n = 1; C[1].g[0] = W.me; W.up = 1; if (prov) *prov = MPI_THREAD_SINGLE; return OK; }
API MPI_Barrier(MPI_Comm c); 
API MPI_Finalize(void) { int k = 0; for (;;) { int busy = 0; for (int d = 0; d < W.n; d++) busy |= qh[d] != 0; if (!busy) break; spin(&k); } MPI_Barrier(MPI_COMM_WORLD); for (;;) { int busy = 0; for (int d = 0; d < W.n; d++) busy |= qh[d] != 0; if (!busy) break; progress(); } W.fin = 1; return OK; }
API MPI_Abort(MPI_Comm c, int e) { (void)c; fflush(0); TerminateProcess(GetCurrentProcess(), e ? e : 1); return OK; }
API MPI_Comm_rank(MPI_Comm c, int *r) { *r = cm(c)->me; return OK; }  API MPI_Comm_size(MPI_Comm c, int *n) { *n = cm(c)->n; return OK; }  API MPI_Comm_set_name(MPI_Comm c, const char *n) { (void)c; (void)n; return OK; }
API MPI_Comm_get_attr(MPI_Comm c, int k, void *v, int *f) { static int ub = 0x3fffffff; (void)c; *f = k == MPI_TAG_UB; if (*f) *(int **)v = &ub; return OK; }
API MPI_Send(const void *b, int n, MPI_Datatype t, int d, int tag, MPI_Comm c) { if (d == MPI_PROC_NULL) return OK; comm *q = cm(c); int i = isend(b, (int64_t)n*tsize(t), q->g[d], tag, q->ctx, q->me, 0, 0); waitr(i); R[i]->used = 0; return OK; }
API MPI_Ssend(const void *b, int n, MPI_Datatype t, int d, int tag, MPI_Comm c) { comm *q = cm(c); int i = isend(b, (int64_t)n*tsize(t), q->g[d], tag, q->ctx, q->me, 1, 0); waitr(i); R[i]->used = 0; return OK; }
API MPI_Bsend(const void *b, int n, MPI_Datatype t, int d, int tag, MPI_Comm c) { comm *q = cm(c); int64_t l = (int64_t)n*tsize(t); char *m = malloc(l+1); memcpy(m, b, l); req *r; isend(m, l, q->g[d], tag, q->ctx, q->me, 0, &r); r->own = m; r->freed = 1; progress(); return OK; }
API MPI_Buffer_attach(void *b, int n) { (void)b; (void)n; return OK; }  API MPI_Buffer_detach(void *b, int *n) { *(void **)b = 0; *n = 0; return OK; }
API MPI_Isend(const void *b, int n, MPI_Datatype t, int d, int tag, MPI_Comm c, MPI_Request *r) { comm *q = cm(c); *r = hr(isend(b, (int64_t)n*tsize(t), q->g[d], tag, q->ctx, q->me, 0, 0)); progress(); return OK; }
API MPI_Issend(const void *b, int n, MPI_Datatype t, int d, int tag, MPI_Comm c, MPI_Request *r) { comm *q = cm(c); *r = hr(isend(b, (int64_t)n*tsize(t), q->g[d], tag, q->ctx, q->me, 1, 0)); progress(); return OK; }
API MPI_Irecv(void *b, int n, MPI_Datatype t, int s, int tag, MPI_Comm c, MPI_Request *r) { *r = hr(irecv(b, (int64_t)n*tsize(t), s, tag, cm(c)->ctx, 0)); return OK; }
API MPI_Recv(void *b, int n, MPI_Datatype t, int s, int tag, MPI_Comm c, MPI_Status *st) { int i = irecv(b, (int64_t)n*tsize(t), s, tag, cm(c)->ctx, 0); waitr(i); put(i, st); return OK; }
API MPI_Iprobe(int s, int tag, MPI_Comm c, int *f, MPI_Status *st) { req r; memset(&r, 0, offsetof(req, sub)); r.ctx = cm(c)->ctx; r.src = s; r.tag = tag; *f = 0; progress(); for (msg *m = unexp; m; m = m->next) if (fits(&r, &m->h)) { *f = 1; if (st && st != MPI_STATUS_IGNORE) { finish(m, &r); *st = r.st; } break; } return OK; }
API MPI_Probe(int s, int tag, MPI_Comm c, MPI_Status *st) { int f = 0, k = 0; for (;;) { MPI_Iprobe(s, tag, c, &f, st); if (f) return OK; spin(&k); } }
API MPI_Get_count(const MPI_Status *s, MPI_Datatype t, int *n) { int64_t b = (uint32_t)s->internal[0]|(int64_t)s->internal[1]<<32; int z = tsize(t); *n = b%z ? MPI_UNDEFINED : (int)(b/z); return OK; }
API MPI_Get_elements_x(const MPI_Status *s, MPI_Datatype t, MPI_Count *n) { int64_t b = (uint32_t)s->internal[0]|(int64_t)s->internal[1]<<32; int z = tsize(t); *n = b%z ? MPI_UNDEFINED : b/z; return OK; }
#define IX(r) ((r)&0xffffff)
API MPI_Wait(MPI_Request *r, MPI_Status *s) { if (*r == MPI_REQUEST_NULL) return OK; waitr(IX(*r)); put(IX(*r), s); *r = MPI_REQUEST_NULL; return OK; }
API MPI_Waitall(int n, MPI_Request *r, MPI_Status *s) { for (int i = 0; i < n; i++) MPI_Wait(r+i, s == MPI_STATUSES_IGNORE || !s ? MPI_STATUS_IGNORE : s+i); return OK; }
API MPI_Test(MPI_Request *r, int *f, MPI_Status *s) { *f = 1; if (*r == MPI_REQUEST_NULL) return OK; progress(); if (!isdone(R[IX(*r)])) { *f = 0; return OK; } put(IX(*r), s); *r = MPI_REQUEST_NULL; return OK; }
API MPI_Testall(int n, MPI_Request *r, int *f, MPI_Status *s) { progress(); *f = 1; for (int i = 0; i < n; i++) if (r[i] != MPI_REQUEST_NULL && !isdone(R[IX(r[i])])) { *f = 0; return OK; } return MPI_Waitall(n, r, s); }
API MPI_Testsome(int n, MPI_Request *r, int *o, int *ix, MPI_Status *s) { int live = 0; *o = 0; progress(); for (int i = 0; i < n; i++) if (r[i] != MPI_REQUEST_NULL) { live = 1; if (isdone(R[IX(r[i])])) { put(IX(r[i]), s == MPI_STATUSES_IGNORE || !s ? MPI_STATUS_IGNORE : s+*o); r[i] = MPI_REQUEST_NULL; ix[(*o)++] = i; } } if (!live) *o = MPI_UNDEFINED; return OK; }
API MPI_Waitsome(int n, MPI_Request *r, int *o, int *ix, MPI_Status *s) { int k = 0; for (;;) { MPI_Testsome(n, r, o, ix, s); if (*o) return OK; spin(&k); } }
API MPI_Waitany(int n, MPI_Request *r, int *ix, MPI_Status *s) { int k = 0; for (;;) { int live = 0; for (int i = 0; i < n; i++) if (r[i] != MPI_REQUEST_NULL) { live = 1; if (isdone(R[IX(r[i])])) { put(IX(r[i]), s); r[i] = MPI_REQUEST_NULL; *ix = i; return OK; } } if (!live) { *ix = MPI_UNDEFINED; return OK; } spin(&k); } }
API MPI_Request_free(MPI_Request *r) { if (*r != MPI_REQUEST_NULL) { req *q = R[IX(*r)]; if (q->done) q->used = 0; else q->freed = 1; *r = MPI_REQUEST_NULL; } return OK; }
API MPI_Cancel(MPI_Request *r) { req *q = R[IX(*r)]; if (q->kind == 2 && !q->done) { for (req *p = 0, *a = posted; a; p = a, a = a->next) if (a == q) { if (p) p->next = a->next; else posted = a->next; if (postedT == a) postedT = p; break; } q->done = 1; } return OK; }
API MPI_Ibarrier(MPI_Comm c, MPI_Request *o) { comm *q = cm(c); req *r; int i = newreq(&r), t = 0x20000000+(q->seq++&0xffffff); r->kind = 4; r->comm = (int)(q-C); r->tag = t; if (q->me == 0) for (int d = 1; d < q->n; d++) { int k = irecv(0, 0, d, t, q->ctx+1, 0); R[i]->sub[R[i]->ns++] = k; } else { int k = isend(0, 0, q->g[0], t, q->ctx+1, q->me, 0, 0); R[i]->sub[R[i]->ns++] = k; } *o = hr(i); progress(); return OK; }
// collectives: gather to a root, broadcast back
static void bcast(void *b, int64_t n, int root, comm *c, int t) { if (c->me == root) { req *r; int k[MAXP], m = 0; for (int d = 0; d < c->n; d++) if (d != root) k[m++] = isend(b, n, c->g[d], t, c->ctx+1, c->me, 0, &r); for (int i = 0; i < m; i++) { waitr(k[i]); R[k[i]]->used = 0; } } else rrecv(b, n, c, root, t); }
static void gather(const void *s, void *r, const int64_t *len, const int64_t *off, int root, comm *c, int t) { if (c->me != root) { ssend(s, len[c->me], c, root, t); return; } int k[MAXP]; for (int d = 0; d < c->n; d++) if (d != root) k[d] = irecv((char *)r+off[d], len[d], d, t, c->ctx+1, 0); if (s && (char *)s != (char *)r+off[root]) memmove((char *)r+off[root], s, len[root]); for (int d = 0; d < c->n; d++) if (d != root) { waitr(k[d]); R[k[d]]->used = 0; } }
static void scatter(const void *s, void *r, const int64_t *len, const int64_t *off, int root, comm *c, int t) { if (c->me != root) { rrecv(r, len[c->me], c, root, t); return; } int k[MAXP]; for (int d = 0; d < c->n; d++) if (d != root) k[d] = isend((char *)s+off[d], len[d], c->g[d], t, c->ctx+1, c->me, 0, 0); if (r) memmove(r, (char *)s+off[root], len[root]); for (int d = 0; d < c->n; d++) if (d != root) { waitr(k[d]); R[k[d]]->used = 0; } }
static int kindof(MPI_Datatype t, int *sz) { if ((t&0xff000000) == 0x5c000000) t = T[t&63].base; *sz = tsize(t); switch (t) { case MPI_FLOAT: return 1; case MPI_DOUBLE: case MPI_LONG_DOUBLE: return 2; case MPI_UNSIGNED: case MPI_UNSIGNED_LONG: case MPI_UINT32_T: case MPI_UNSIGNED_LONG_LONG: case MPI_UINT64_T: case MPI_UINT8_T: case MPI_UINT16_T: case MPI_UNSIGNED_CHAR: case MPI_UNSIGNED_SHORT: case MPI_BYTE: case MPI_C_BOOL:  return 3; case MPI_DOUBLE_INT: return 5; default: return 4; } }
#define OPS(Y) { Y *a = A; const Y *b = B; switch (op) { case MPI_SUM: for (int64_t i = 0; i < n; i++) a[i] = (Y)(a[i]+b[i]); break; case MPI_MIN: for (int64_t i = 0; i < n; i++) if (b[i] < a[i]) a[i] = b[i]; break; case MPI_MAX: for (int64_t i = 0; i < n; i++) if (b[i] > a[i]) a[i] = b[i]; break; case MPI_PROD: for (int64_t i = 0; i < n; i++) a[i] = (Y)(a[i]*b[i]); break; \
  case MPI_LAND: for (int64_t i = 0; i < n; i++) a[i] = a[i] && b[i]; break; case MPI_LOR: for (int64_t i = 0; i < n; i++) a[i] = a[i] || b[i]; break; case MPI_LXOR: for (int64_t i = 0; i < n; i++) a[i] = !a[i] != !b[i]; break; case MPI_REPLACE: memcpy(a, b, n*sizeof(Y)); break; default:
#define IOPS(Y) OPS(Y) { switch (op) { case MPI_BAND: for (int64_t i = 0; i < n; i++) a[i] &= b[i]; break; case MPI_BOR: for (int64_t i = 0; i < n; i++) a[i] |= b[i]; break; case MPI_BXOR: for (int64_t i = 0; i < n; i++) a[i] ^= b[i]; break; default: die("this reduction"); } } } }
#define FOPS(Y) OPS(Y) die("this reduction"); } }
typedef struct { double v; int i; } dint;
static void combine(void *A, const void *B, int count, MPI_Datatype t, MPI_Op op) { int z, k = kindof(t, &z); int64_t n = (int64_t)count*tsize(t)/z;
  if (k == 1) FOPS(float) else if (k == 2) FOPS(double) else if (k == 5) { dint *a = A; const dint *b = B; for (int64_t i = 0; i < n; i++) if (op == MPI_MINLOC ? b[i].v < a[i].v || (b[i].v == a[i].v && b[i].i < a[i].i) : b[i].v > a[i].v || (b[i].v == a[i].v && b[i].i < a[i].i)) a[i] = b[i]; }
  else if (k == 3) { if (z == 1) IOPS(uint8_t) else if (z == 2) IOPS(uint16_t) else if (z == 4) IOPS(uint32_t) else IOPS(uint64_t) } else { if (z == 1) IOPS(int8_t) else if (z == 2) IOPS(int16_t) else if (z == 4) IOPS(int32_t) else IOPS(int64_t) } }
static void reduce(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, int root, comm *c, int tag) { int64_t l = (int64_t)n*tsize(t); if (c->me != root) { ssend(s == MPI_IN_PLACE ? r : s, l, c, root, tag); return; } if (s != MPI_IN_PLACE && s != r) memcpy(r, s, l); if (c->n == 1) return; char *m = malloc(l*c->n+1); int k[MAXP]; for (int d = 0; d < c->n; d++) if (d != root) k[d] = irecv(m+l*d, l, d, tag, c->ctx+1, 0); for (int d = 0; d < c->n; d++) if (d != root) { waitr(k[d]); R[k[d]]->used = 0; combine(r, m+l*d, n, t, op); } free(m); }
API MPI_Barrier(MPI_Comm c) { comm *q = cm(c); char x = 0, y = 0; if (q->n == 1) return OK; reduce(&x, &y, 1, MPI_BYTE, MPI_MAX, 0, q, 1); bcast(&y, 1, 0, q, 2); return OK; }
API MPI_Bcast(void *b, int n, MPI_Datatype t, int root, MPI_Comm c) { bcast(b, (int64_t)n*tsize(t), root, cm(c), 3); return OK; }
API MPI_Reduce(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, int root, MPI_Comm c) { reduce(s, r, n, t, op, root, cm(c), 4); return OK; }
API MPI_Allreduce(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, MPI_Comm c) { reduce(s, r, n, t, op, 0, cm(c), 5); bcast(r, (int64_t)n*tsize(t), 0, cm(c), 6); return OK; }
static void even(int64_t l, int64_t *len, int64_t *off, int n) { for (int i = 0; i < n; i++) { len[i] = l; off[i] = l*i; } }
API MPI_Gather(const void *s, int ns, MPI_Datatype ts, void *r, int nr, MPI_Datatype tr, int root, MPI_Comm c) { comm *q = cm(c); int64_t len[MAXP], off[MAXP]; even(q->me == root ? (int64_t)nr*tsize(tr) : (int64_t)ns*tsize(ts), len, off, q->n); gather(s == MPI_IN_PLACE ? 0 : s, r, len, off, root, q, 7); return OK; }
API MPI_Allgather(const void *s, int ns, MPI_Datatype ts, void *r, int nr, MPI_Datatype tr, MPI_Comm c) { (void)ns; (void)ts; comm *q = cm(c); int64_t len[MAXP], off[MAXP], l = (int64_t)nr*tsize(tr); even(l, len, off, q->n); gather(s == MPI_IN_PLACE ? (char *)r+l*q->me : s, r, len, off, 0, q, 8); bcast(r, l*q->n, 0, q, 9); return OK; }
API MPI_Gatherv(const void *s, int ns, MPI_Datatype ts, void *r, const int *nr, const int *d, MPI_Datatype tr, int root, MPI_Comm c) { comm *q = cm(c); int64_t len[MAXP] = {0}, off[MAXP] = {0}; if (q->me == root) for (int i = 0; i < q->n; i++) { len[i] = (int64_t)nr[i]*tsize(tr); off[i] = (int64_t)d[i]*tsize(tr); } else len[q->me] = (int64_t)ns*tsize(ts); gather(s == MPI_IN_PLACE ? 0 : s, r, len, off, root, q, 10); return OK; }
API MPI_Scatter(const void *s, int ns, MPI_Datatype ts, void *r, int nr, MPI_Datatype tr, int root, MPI_Comm c) { comm *q = cm(c); int64_t len[MAXP], off[MAXP]; even(q->me == root ? (int64_t)ns*tsize(ts) : (int64_t)nr*tsize(tr), len, off, q->n); scatter(s, r == MPI_IN_PLACE ? 0 : r, len, off, root, q, 11); return OK; }
API MPI_Scatterv(const void *s, const int *ns, const int *d, MPI_Datatype ts, void *r, int nr, MPI_Datatype tr, int root, MPI_Comm c) { comm *q = cm(c); int64_t len[MAXP] = {0}, off[MAXP] = {0}; if (q->me == root) for (int i = 0; i < q->n; i++) { len[i] = (int64_t)ns[i]*tsize(ts); off[i] = (int64_t)d[i]*tsize(ts); } else len[q->me] = (int64_t)nr*tsize(tr); scatter(s, r == MPI_IN_PLACE ? 0 : r, len, off, root, q, 12); return OK; }
API MPI_Alltoall(const void *s, int ns, MPI_Datatype ts, void *r, int nr, MPI_Datatype tr, MPI_Comm c) { comm *q = cm(c); int64_t l = (int64_t)nr*tsize(tr); (void)ns; (void)ts; char *m = 0; if (s == MPI_IN_PLACE) { m = malloc(l*q->n+1); memcpy(m, r, l*q->n); s = m; } int a[MAXP], b[MAXP]; for (int d = 0; d < q->n; d++) if (d != q->me) a[d] = irecv((char *)r+l*d, l, d, 13, q->ctx+1, 0); for (int d = 0; d < q->n; d++) if (d != q->me) b[d] = isend((char *)s+l*d, l, q->g[d], 13, q->ctx+1, q->me, 0, 0); memcpy((char *)r+l*q->me, (char *)s+l*q->me, l); for (int d = 0; d < q->n; d++) if (d != q->me) { waitr(a[d]); waitr(b[d]); R[a[d]]->used = R[b[d]]->used = 0; } free(m); return OK; }
static int scan(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, MPI_Comm c, int ex) { comm *q = cm(c); int64_t l = (int64_t)n*tsize(t); char *mine = malloc(l+1), *acc = malloc(l+1); memcpy(mine, s == MPI_IN_PLACE ? r : s, l); if (q->me) { rrecv(acc, l, q, q->me-1, 14); if (ex) memcpy(r, acc, l); combine(acc, mine, n, t, op); } else memcpy(acc, mine, l); if (!ex) memcpy(r, acc, l); if (q->me+1 < q->n) ssend(acc, l, q, q->me+1, 14); free(mine); free(acc); return OK; }
API MPI_Scan(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, MPI_Comm c) { return scan(s, r, n, t, op, c, 0); }  API MPI_Exscan(const void *s, void *r, int n, MPI_Datatype t, MPI_Op op, MPI_Comm c) { return scan(s, r, n, t, op, c, 1); }
// communicators, groups, types
static int newcomm(void) { for (int i = 2; i < 256; i++) if (!C[i].used) { memset(C+i, 0, sizeof *C); C[i].used = 1; return i; } die("this many communicators"); return 0; }
static int agree(MPI_Comm c) { int a = nextctx, b; MPI_Allreduce(&a, &b, 1, MPI_INT, MPI_MAX, c); nextctx = b+2; return b; }
API MPI_Comm_dup(MPI_Comm c, MPI_Comm *o) { int x = agree(c), i = newcomm(); C[i] = *cm(c); C[i].ctx = x; C[i].seq = 0; *o = hc(i); return OK; }
API MPI_Comm_free(MPI_Comm *c) { if (*c != MPI_COMM_NULL && cm(*c) > C+1) cm(*c)->used = 0; *c = MPI_COMM_NULL; return OK; }
API MPI_Comm_split(MPI_Comm c, int col, int key, MPI_Comm *o) { comm *q = cm(c); int v[2] = {col, key}, a[2*MAXP]; MPI_Allgather(v, 2, MPI_INT, a, 2, MPI_INT, c); int x = agree(c); nextctx += 2*q->n; if (col == MPI_UNDEFINED) { *o = MPI_COMM_NULL; return OK; } int lead = 0; while (a[2*lead] != col) lead++; int i = newcomm(), id[MAXP]; comm *p = C+i; p->ctx = x+2*lead; for (int d = 0; d < q->n; d++) if (a[2*d] == col) { int j = p->n++; while (j > 0 && a[2*id[j-1]+1] > a[2*d+1]) { id[j] = id[j-1]; j--; } id[j] = d; } for (int j = 0; j < p->n; j++) { p->g[j] = q->g[id[j]]; if (id[j] == q->me) p->me = j; } *o = hc(i); return OK; }
API MPI_Comm_split_type(MPI_Comm c, int ty, int key, MPI_Info in, MPI_Comm *o) { (void)in; return MPI_Comm_split(c, ty == MPI_UNDEFINED ? MPI_UNDEFINED : 0, key, o); }
static group *gr(MPI_Group g) { return G+(g&255); } static int newgroup(void) { for (int i = 1; i < 256; i++) if (!G[i].used) { memset(G+i, 0, sizeof *G); G[i].used = 1; return i; } die("this many groups"); return 0; }
API MPI_Comm_group(MPI_Comm c, MPI_Group *o) { int i = newgroup(); G[i].n = cm(c)->n; memcpy(G[i].g, cm(c)->g, sizeof G[i].g); *o = (MPI_Group)(0x48000000|i); return OK; }
API MPI_Group_incl(MPI_Group g, int n, const int *r, MPI_Group *o) { int i = newgroup(); G[i].n = n; for (int k = 0; k < n; k++) G[i].g[k] = gr(g)->g[r[k]]; *o = (MPI_Group)(0x48000000|i); return OK; }
API MPI_Group_size(MPI_Group g, int *n) { *n = g == MPI_GROUP_NULL || g == MPI_GROUP_EMPTY ? 0 : gr(g)->n; return OK; }  API MPI_Group_free(MPI_Group *g) { if (*g != MPI_GROUP_NULL && *g != MPI_GROUP_EMPTY) gr(*g)->used = 0; *g = MPI_GROUP_NULL; return OK; }
API MPI_Group_translate_ranks(MPI_Group a, int n, const int *r, MPI_Group b, int *o) { for (int i = 0; i < n; i++) { o[i] = MPI_UNDEFINED; for (int k = 0; k < gr(b)->n; k++) if (gr(b)->g[k] == gr(a)->g[r[i]]) o[i] = k; } return OK; }
API MPI_Comm_create(MPI_Comm c, MPI_Group g, MPI_Comm *o) { int x = agree(c); *o = MPI_COMM_NULL; if (g == MPI_GROUP_NULL || g == MPI_GROUP_EMPTY) return OK; for (int k = 0; k < gr(g)->n; k++) if (gr(g)->g[k] == W.me) { int i = newcomm(); C[i].ctx = x; C[i].n = gr(g)->n; C[i].me = k; memcpy(C[i].g, gr(g)->g, sizeof C[i].g); *o = hc(i); } return OK; }
API MPI_Type_contiguous(int n, MPI_Datatype b, MPI_Datatype *o) { int i = nT++; if (i > 63) die("this many types"); T[i].size = n*tsize(b); T[i].count = n; T[i].base = (b&0xff000000) == 0x5c000000 ? T[b&63].base : b; T[i].name[0] = 0; *o = (MPI_Datatype)(0x5c000000|i); return OK; }
API MPI_Type_commit(MPI_Datatype *t) { (void)t; return OK; }  API MPI_Type_free(MPI_Datatype *t) { *t = MPI_DATATYPE_NULL; return OK; }  API MPI_Type_size(MPI_Datatype t, int *n) { *n = tsize(t); return OK; }
API MPI_Type_set_name(MPI_Datatype t, const char *n) { if ((t&0xff000000) == 0x5c000000) strncpy(T[t&63].name, n, 63); return OK; }  API MPI_Type_get_name(MPI_Datatype t, char *n, int *l) { strcpy(n, (t&0xff000000) == 0x5c000000 ? T[t&63].name : "basic"); *l = (int)strlen(n); return OK; }
// memory windows and parallel files are refused in stubs.c: OpenFOAM only uses them with options we never switch on
