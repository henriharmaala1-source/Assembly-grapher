// Self-test: every pattern OpenFOAM uses, with large messages, wildcards and the "who sends to me?" handshake.
#define MSMPI_NO_SAL
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "mpi.h"
#define CHECK(x) if (!(x)) { printf("rank %d FAILED line %d: %s\n", me, __LINE__, #x); fflush(stdout); return 1; }
int main(int ac, char **av) {
  int n, me, p; MPI_Init_thread(&ac, &av, 0, &p); MPI_Comm_rank(MPI_COMM_WORLD, &me); MPI_Comm_size(MPI_COMM_WORLD, &n); MPI_Comm c; MPI_Comm_dup(MPI_COMM_WORLD, &c); srand(me+1);
  double a = me+1, s; for (int i = 0; i < 2000; i++) { MPI_Allreduce(&a, &s, 1, MPI_DOUBLE, MPI_SUM, c); CHECK(s == n*(n+1)/2.) }
  int N = 700000; double *x = malloc(8*N), *y = malloc(8*N*n); MPI_Request *r = malloc(sizeof *r*2*n); for (int i = 0; i < N; i++) x[i] = me*1e6+i;      // 5.6 MB to everybody at once, bigger than the buffers
  for (int d = 0; d < n; d++) MPI_Irecv(y+(size_t)N*d, N, MPI_DOUBLE, d, 5, c, r+d); for (int d = 0; d < n; d++) MPI_Isend(x, N, MPI_DOUBLE, d, 5, c, r+n+d); MPI_Waitall(2*n, r, MPI_STATUSES_IGNORE); for (int d = 0; d < n; d++) for (int i = 0; i < N; i += 997) CHECK(y[(size_t)N*d+i] == d*1e6+i)
  for (int k = 0; k < 200; k++) {                                                         // consensus exchange: synchronous sends + probe + non-blocking barrier
    int m = 0, want = 0, got = 0, to[64] = {0}, cnt[64]; int v[64][50]; for (int d = 0; d < n; d++) if (rand()%3 == 0) { to[d] = 1; for (int i = 0; i < 50; i++) v[d][i] = me*1000+k; }
    MPI_Alltoall(to, 1, MPI_INT, cnt, 1, MPI_INT, MPI_COMM_WORLD); for (int d = 0; d < n; d++) if (to[d]) MPI_Issend(v[d], 1+rand()%50, MPI_INT, d, 77, c, r+m++); for (int d = 0; d < n; d++) want += cnt[d]; MPI_Request b = MPI_REQUEST_NULL; int bar = 0;
    for (;;) { int f; MPI_Status st; MPI_Iprobe(MPI_ANY_SOURCE, 77, c, &f, &st); if (f) { int q, w[50]; MPI_Get_count(&st, MPI_INT, &q); MPI_Recv(w, q, MPI_INT, st.MPI_SOURCE, 77, c, MPI_STATUS_IGNORE); CHECK(q >= 1 && q <= 50 && w[q-1] == st.MPI_SOURCE*1000+k) got++; }
      if (bar) { MPI_Test(&b, &f, MPI_STATUS_IGNORE); if (f) break; } else { MPI_Testall(m, r, &f, MPI_STATUSES_IGNORE); if (f) { MPI_Ibarrier(c, &b); bar = 1; } } }
    CHECK(got == want) }
  MPI_Comm h; MPI_Comm_split(c, me%2, -me, &h); int hr, hn; MPI_Comm_rank(h, &hr); MPI_Comm_size(h, &hn); int q = me, z; MPI_Allreduce(&q, &z, 1, MPI_INT, MPI_MAX, h); CHECK(z == n-1-((n-1)%2 != me%2)) int root = me; MPI_Bcast(&root, 1, MPI_INT, 0, h); CHECK(root == z)
  int len[64], off[64], tot = 0; for (int d = 0; d < n; d++) { len[d] = d*3; off[d] = tot; tot += len[d]; } int *g = calloc(tot+1, 4), mine[200], back[200]; for (int i = 0; i < 3*me; i++) mine[i] = me*100+i; MPI_Gatherv(mine, 3*me, MPI_INT, g, len, off, MPI_INT, 0, c); if (!me) for (int d = 0; d < n; d++) for (int i = 0; i < len[d]; i++) CHECK(g[off[d]+i] == d*100+i) MPI_Scatterv(g, len, off, MPI_INT, back, 3*me, MPI_INT, 0, c); for (int i = 0; i < 3*me; i++) CHECK(back[i] == mine[i])
  int e = 0; MPI_Exscan(&a, &s, 1, MPI_DOUBLE, MPI_SUM, c); if (me) CHECK(s == me*(me+1)/2.) char bb[32]; MPI_Bsend("hi", 3, MPI_CHAR, (me+1)%n, 9, c); MPI_Recv(bb, 32, MPI_CHAR, MPI_ANY_SOURCE, 9, c, MPI_STATUS_IGNORE); CHECK(bb[1] == 'i') (void)e;
  MPI_Finalize(); if (!me) printf("minimpi: all ok with %d processes\n", n); return 0;
}
