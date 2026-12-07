// Rubik two-phase solver core. Own implementation from cube geometry +
// Kociemba coordinate theory (public algorithm background). No solver source copied.
#![cfg_attr(target_arch = "wasm32", no_std)]

#[cfg(target_arch = "wasm32")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! { loop {} }

// Faces U R F D L B = 0..5. Move id = face*3+power (0 quarter CW,1 half,2 quarter CCW).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Cubie { pub cp: [u8; 8], pub co: [u8; 8], pub ep: [u8; 12], pub eo: [u8; 12] }
impl Cubie {
    pub fn solved() -> Self { Cubie { cp: [0,1,2,3,4,5,6,7], co: [0;8], ep: [0,1,2,3,4,5,6,7,8,9,10,11], eo: [0;12] } }
    pub fn is_solved(&self) -> bool { *self == Cubie::solved() }
}

// ---- facelet geometry ----
const NORMALS: [[i8;3];6] = [[0,1,0],[1,0,0],[0,0,1],[0,-1,0],[-1,0,0],[0,0,-1]];
const RIGHTS: [[i8;3];6] = [[1,0,0],[0,0,-1],[1,0,0],[1,0,0],[0,0,1],[-1,0,0]];
const DOWNS: [[i8;3];6] = [[0,0,1],[0,-1,0],[0,-1,0],[0,0,-1],[0,-1,0],[0,-1,0]];

fn facelet_pos_normal(idx: usize) -> ([i8;3],[i8;3]) {
    let face = idx / 9; let r = ((idx % 9) / 3) as i8 - 1; let c = ((idx % 9) % 3) as i8 - 1;
    let mut p = NORMALS[face];
    for k in 0..3 { p[k] += RIGHTS[face][k]*c + DOWNS[face][k]*r; }
    (p, NORMALS[face])
}
fn facelet_index(pos: [i8;3], normal: [i8;3]) -> usize {
    for i in 0..54 { let (p,n) = facelet_pos_normal(i); if p == pos && n == normal { return i; } }
    255
}
// rotate vector by +90deg (right-hand rule) about axis 0=x,1=y,2=z, `times` times
fn rot_axis(v: [i8;3], axis: usize, times: i32) -> [i8;3] {
    let mut v = v;
    for _ in 0..(times.rem_euclid(4)) {
        v = match axis {
            0 => [v[0], -v[2], v[1]],
            1 => [v[2], v[1], -v[0]],
            _ => [-v[1], v[0], v[2]],
        };
    }
    v
}
// Face turn clockwise seen from outside = -90deg about outward normal.
fn turn_perm(face: usize) -> [u8;54] {
    let axis = match face { 0|3 => 1, 1|4 => 0, _ => 2 };
    let sign: i32 = if face < 3 { -1 } else { 1 }; // outward normal is +axis for U,R,F
    let layer: i8 = if face < 3 { 1 } else { -1 };
    let mut perm = [0u8;54];
    for i in 0..54 {
        let (p,n) = facelet_pos_normal(i);
        if p[axis] == layer {
            let p2 = rot_axis(p, axis, sign);
            let n2 = rot_axis(n, axis, sign);
            perm[facelet_index(p2,n2)] = i as u8;
        } else { perm[i] = i as u8; }
    }
    perm
}
pub fn move_facelet_perm(m: usize) -> [u8;54] {
    let q = turn_perm(m/3);
    let mut perm: [u8;54] = core::array::from_fn(|i| i as u8);
    for _ in 0..=(m%3) {
        let mut next = [0u8;54];
        for i in 0..54 { next[i] = perm[q[i] as usize]; }
        perm = next;
    }
    perm
}
pub fn apply_facelet_move(f: &[u8;54], m: usize) -> [u8;54] {
    let perm = move_facelet_perm(m);
    core::array::from_fn(|i| f[perm[i] as usize])
}

// corner/edge facelet lists (Kociemba notation, interface definition)
const fn fl(face: usize, n: usize) -> u8 { (face*9 + n - 1) as u8 }
const CORNER_FACELET: [[u8;3];8] = [
    [fl(0,9),fl(1,1),fl(2,3)],[fl(0,7),fl(2,1),fl(4,3)],[fl(0,1),fl(4,1),fl(5,3)],[fl(0,3),fl(5,1),fl(1,3)],
    [fl(3,3),fl(2,9),fl(1,7)],[fl(3,1),fl(4,9),fl(2,7)],[fl(3,7),fl(5,9),fl(4,7)],[fl(3,9),fl(1,9),fl(5,7)],
];
const EDGE_FACELET: [[u8;2];12] = [
    [fl(0,6),fl(1,2)],[fl(0,8),fl(2,2)],[fl(0,4),fl(4,2)],[fl(0,2),fl(5,2)],
    [fl(3,6),fl(1,8)],[fl(3,2),fl(2,8)],[fl(3,4),fl(4,8)],[fl(3,8),fl(5,8)],
    [fl(2,6),fl(1,4)],[fl(2,4),fl(4,6)],[fl(5,6),fl(4,4)],[fl(5,4),fl(1,6)],
];
const CORNER_COLORS: [[u8;3];8] = [[0,1,2],[0,2,4],[0,4,5],[0,5,1],[3,2,1],[3,4,2],[3,5,4],[3,1,5]];
const EDGE_COLORS: [[u8;2];12] = [[0,1],[0,2],[0,4],[0,5],[3,1],[3,2],[3,4],[3,5],[2,1],[2,4],[5,4],[5,1]];

pub fn parse_facelets(f: &[u8;54]) -> Cubie {
    let mut c = Cubie::solved();
    for i in 0..8 {
        let cols = [f[CORNER_FACELET[i][0] as usize], f[CORNER_FACELET[i][1] as usize], f[CORNER_FACELET[i][2] as usize]];
        for piece in 0..8 {
            let hc = CORNER_COLORS[piece];
            if cols.contains(&hc[0]) && cols.contains(&hc[1]) && cols.contains(&hc[2]) { c.cp[i] = piece as u8; break; }
        }
        for k in 0..3 { if cols[k] == 0 || cols[k] == 3 { c.co[i] = k as u8; break; } }
    }
    for i in 0..12 {
        let cols = [f[EDGE_FACELET[i][0] as usize], f[EDGE_FACELET[i][1] as usize]];
        for piece in 0..12 {
            let hc = EDGE_COLORS[piece];
            if (cols[0]==hc[0] && cols[1]==hc[1]) || (cols[0]==hc[1] && cols[1]==hc[0]) { c.ep[i] = piece as u8; break; }
        }
        let primary = if EDGE_COLORS[c.ep[i] as usize][0] == 0 || EDGE_COLORS[c.ep[i] as usize][0] == 3 {
            EDGE_COLORS[c.ep[i] as usize][0]
        } else { EDGE_COLORS[c.ep[i] as usize][0] }; // slice edges: F/B is first home colour
        c.eo[i] = if cols[0] == primary { 0 } else { 1 };
    }
    c
}
pub fn to_facelets(c: &Cubie) -> [u8;54] {
    let mut f = [0u8;54];
    for face in 0..6 { f[face*9+4] = face as u8; }
    for i in 0..8 { for k in 0..3 {
        f[CORNER_FACELET[i][(k + c.co[i] as usize) % 3] as usize] = CORNER_COLORS[c.cp[i] as usize][k];
    } }
    for i in 0..12 { for k in 0..2 {
        f[EDGE_FACELET[i][(k + c.eo[i] as usize) % 2] as usize] = EDGE_COLORS[c.ep[i] as usize][k];
    } }
    f
}
pub fn inverse_cubie(c: &Cubie) -> Cubie {
    let mut inv = Cubie::solved();
    for i in 0..8 { inv.cp[c.cp[i] as usize] = i as u8; inv.co[c.cp[i] as usize] = (3 - c.co[i]) % 3; }
    for i in 0..12 { inv.ep[c.ep[i] as usize] = i as u8; inv.eo[c.ep[i] as usize] = c.eo[i]; }
    inv
}
// rotate whole cube: axis/times +90deg RH; relabel colours so centres are solved again
pub fn rotate_cubie(c: &Cubie, axis: usize, times: i32) -> Cubie {
    let f = to_facelets(c);
    let mut out = [0u8;54];
    // colour relabel: original face colour -> face whose normal is rotated normal
    let mut relabel = [0u8;6];
    for face in 0..6 {
        let n = rot_axis(NORMALS[face], axis, times);
        for g in 0..6 { if NORMALS[g] == n { relabel[face] = g as u8; } }
    }
    for i in 0..54 {
        let (p,n) = facelet_pos_normal(i);
        let dest = facelet_index(rot_axis(p,axis,times), rot_axis(n,axis,times));
        out[dest] = relabel[f[i] as usize];
    }
    parse_facelets(&out)
}
pub fn rotated_face(face: usize, axis: usize, times: i32) -> usize {
    let n = rot_axis(NORMALS[face], axis, times);
    for g in 0..6 { if NORMALS[g] == n { return g; } }
    face
}

// ---- coordinates ----
pub fn twist_of(c: &Cubie) -> usize { let mut t=0; for i in 0..7 { t = t*3 + c.co[i] as usize; } t }
pub fn flip_of(c: &Cubie) -> usize { let mut t=0; for i in 0..11 { t = t*2 + c.eo[i] as usize; } t }
fn perm_rank(p: &[u8]) -> usize {
    let n = p.len(); let mut rank = 0usize; let mut used: u32 = 0;
    for i in 0..n {
        let v = p[i] as u32;
        let smaller = (v - (used & ((1u32<<v)-1)).count_ones()) as usize;
        rank = rank * (n - i) + smaller;
        used |= 1u32<<v;
    }
    rank
}
fn perm_unrank(mut rank: usize, n: usize, out: &mut [u8]) {
    let mut avail = [0u8;12]; for i in 0..n { avail[i] = i as u8; }
    let mut fact = [1usize;13]; for i in 1..13 { fact[i] = fact[i-1]*i; }
    for i in 0..n {
        let f = fact[n-1-i]; let idx = rank / f; rank %= f;
        out[i] = avail[idx];
        for j in idx..n-1 { avail[j] = avail[j+1]; }
    }
}

// ---- tables (static, generated at init) ----
pub const PHASE2_MOVES: [usize;10] = [0,1,2,9,10,11,4,13,7,16]; // U U2 U' D D2 D' R2 L2 F2 B2
static mut MOVE_CUBIE: [Cubie;18] = [Cubie{cp:[0;8],co:[0;8],ep:[0;12],eo:[0;12]};18];
static mut TWIST_MOVE: [[u16;18];2187] = [[0;18];2187];
static mut FLIP_MOVE: [[u16;18];2048] = [[0;18];2048];
static mut SLICE_MOVE: [[u16;18];495] = [[0;18];495];
static mut SLICE_MASK_RANK: [i16;4096] = [0;4096];
static mut SLICE_GOAL: usize = 0;
static mut CP_MOVE: [[u16;10];40320] = [[0;10];40320];
static mut EP_MOVE: [[u16;10];40320] = [[0;10];40320];
static mut SP_MOVE: [[u16;10];24] = [[0;10];24];
static mut PRUNE_ST: [u8;495*2187] = [0;495*2187];
static mut PRUNE_SF: [u8;495*2048] = [0;495*2048];
static mut PRUNE_TF: [u8;2187*2048] = [0;2187*2048];
static mut PRUNE_CS: [u8;40320*24] = [0;40320*24];
static mut PRUNE_ES: [u8;40320*24] = [0;40320*24];
static mut QUEUE: [u32;2187*2048] = [0;2187*2048];
static mut INITED: bool = false;
pub static mut USE_TF: bool = true;
pub static mut H1_MODE: u8 = 0;
pub static mut PREMOVE: usize = 0; //0 both 1 ST only 2 SF only

pub fn apply_move(c: &Cubie, m: usize) -> Cubie {
    unsafe {
        let mv = &MOVE_CUBIE[m];
        let mut out = Cubie::solved();
        for to in 0..8 { let from = mv.cp[to] as usize; out.cp[to]=c.cp[from]; out.co[to]=(c.co[from]+mv.co[to])%3; }
        for to in 0..12 { let from = mv.ep[to] as usize; out.ep[to]=c.ep[from]; out.eo[to]=(c.eo[from]+mv.eo[to])%2; }
        out
    }
}
fn slice_of(c: &Cubie) -> usize {
    let mut mask = 0usize;
    for i in 0..12 { if c.ep[i] >= 8 { mask |= 1<<i; } }
    unsafe { SLICE_MASK_RANK[mask] as usize }
}
fn bfs_prune(table: &mut [u8], a_size: usize, b_size: usize, a_goal: usize, b_goal: usize,
             a_move: impl Fn(usize,usize)->usize, b_move: impl Fn(usize,usize)->usize, moves: &[usize]) {
    for v in table.iter_mut() { *v = 255; }
    unsafe {
        let mut head = 0usize; let mut tail = 0usize;
        let start = a_goal*b_size + b_goal;
        table[start] = 0; QUEUE[tail] = start as u32; tail += 1;
        while head < tail {
            let cur = QUEUE[head] as usize; head += 1;
            let d = table[cur];
            let a = cur / b_size; let b = cur % b_size;
            for &m in moves {
                let na = a_move(a,m); let nb = b_move(b,m);
                let idx = na*b_size + nb;
                if table[idx] == 255 { table[idx] = d+1; QUEUE[tail] = idx as u32; tail += 1; }
            }
            let _ = a_size;
        }
    }
}
pub fn init_tables() {
    unsafe {
        if INITED { return; }
        // move cubies from facelet geometry
        let solved_f = to_facelets(&Cubie::solved());
        for m in 0..18 { MOVE_CUBIE[m] = parse_facelets(&apply_facelet_move(&solved_f, m)); }
        for v in SLICE_MASK_RANK.iter_mut() { *v = -1; }
        // slice combos
        let mut rank = 0usize;
        for a in 0..12 { for b in a+1..12 { for cc in b+1..12 { for d in cc+1..12 {
            let mask = (1<<a)|(1<<b)|(1<<cc)|(1<<d);
            SLICE_MASK_RANK[mask] = rank as i16; rank += 1;
        } } } }
        SLICE_GOAL = SLICE_MASK_RANK[0b1111<<8] as usize;
        // twist move
        for t in 0..2187 {
            let mut c = Cubie::solved(); let mut x = t; let mut sum = 0u8;
            for i in (0..7).rev() { c.co[i] = (x%3) as u8; sum += c.co[i]; x/=3; }
            c.co[7] = (3 - sum%3)%3;
            for m in 0..18 { TWIST_MOVE[t][m] = twist_of(&apply_move(&c,m)) as u16; }
        }
        for t in 0..2048 {
            let mut c = Cubie::solved(); let mut x = t; let mut sum = 0u8;
            for i in (0..11).rev() { c.eo[i] = (x%2) as u8; sum += c.eo[i]; x/=2; }
            c.eo[11] = sum%2;
            for m in 0..18 { FLIP_MOVE[t][m] = flip_of(&apply_move(&c,m)) as u16; }
        }
        // slice move: representative ep with slice pieces at combo positions
        let mut combos = [[0usize;4];495]; let mut r = 0usize;
        for a in 0..12 { for b in a+1..12 { for cc in b+1..12 { for d in cc+1..12 {
            combos[r] = [a,b,cc,d]; r += 1;
        } } } }
        for s in 0..495 {
            let mut c = Cubie::solved();
            let mut ud = 0u8; let mut sl = 8u8;
            for i in 0..12 {
                if combos[s].contains(&i) { c.ep[i]=sl; sl+=1; } else { c.ep[i]=ud; ud+=1; }
            }
            for m in 0..18 { SLICE_MOVE[s][m] = slice_of(&apply_move(&c,m)) as u16; }
        }
        for p in 0..40320 {
            let mut c = Cubie::solved(); perm_unrank(p, 8, &mut c.cp);
            for (slot,&m) in PHASE2_MOVES.iter().enumerate() {
                CP_MOVE[p][slot] = perm_rank(&apply_move(&c,m).cp) as u16;
            }
            let mut c2 = Cubie::solved(); let mut ep8 = [0u8;8]; perm_unrank(p, 8, &mut ep8);
            for i in 0..8 { c2.ep[i]=ep8[i]; }
            for (slot,&m) in PHASE2_MOVES.iter().enumerate() {
                let nc = apply_move(&c2,m);
                EP_MOVE[p][slot] = perm_rank(&nc.ep[0..8]) as u16;
            }
        }
        for p in 0..24 {
            let mut c = Cubie::solved(); let mut sp = [0u8;4]; perm_unrank(p, 4, &mut sp);
            for i in 0..4 { c.ep[8+i]=sp[i]+8; }
            for (slot,&m) in PHASE2_MOVES.iter().enumerate() {
                let nc = apply_move(&c,m);
                let vals = [nc.ep[8]-8, nc.ep[9]-8, nc.ep[10]-8, nc.ep[11]-8];
                SP_MOVE[p][slot] = perm_rank(&vals) as u16;
            }
        }
        let all18: [usize;18] = core::array::from_fn(|i| i);
        bfs_prune(&mut *(&raw mut PRUNE_ST), 495, 2187, SLICE_GOAL, 0,
            &|a:usize,m:usize| SLICE_MOVE[a][m] as usize, &|b:usize,m:usize| TWIST_MOVE[b][m] as usize, &all18);
        bfs_prune(&mut *(&raw mut PRUNE_SF), 495, 2048, SLICE_GOAL, 0,
            &|a:usize,m:usize| SLICE_MOVE[a][m] as usize, &|b:usize,m:usize| FLIP_MOVE[b][m] as usize, &all18);
        if USE_TF {
            bfs_prune(&mut *(&raw mut PRUNE_TF), 2187, 2048, 0, 0,
                &|a:usize,m:usize| TWIST_MOVE[a][m] as usize, &|b:usize,m:usize| FLIP_MOVE[b][m] as usize, &all18);
        }
        let slots: [usize;10] = core::array::from_fn(|i| i);
        bfs_prune(&mut *(&raw mut PRUNE_CS), 40320, 24, 0, 0,
            &|a:usize,m:usize| CP_MOVE[a][m] as usize, &|b:usize,m:usize| SP_MOVE[b][m] as usize, &slots);
        bfs_prune(&mut *(&raw mut PRUNE_ES), 40320, 24, 0, 0,
            &|a:usize,m:usize| EP_MOVE[a][m] as usize, &|b:usize,m:usize| SP_MOVE[b][m] as usize, &slots);
        INITED = true;
    }
}
#[inline] fn h1(twist: usize, flip: usize, slice: usize) -> usize {
    unsafe {
        let a = if H1_MODE==2 {0} else { *PRUNE_ST.get_unchecked(slice*2187+twist) as usize };
        let b = if H1_MODE==1 {0} else { *PRUNE_SF.get_unchecked(slice*2048+flip) as usize };
        let mut h = if a>b {a} else {b};
        if USE_TF || H1_MODE==3 { let c = *PRUNE_TF.get_unchecked(twist*2048+flip) as usize; if c>h {h=c;} }
        h
    }
}
#[inline] fn h1_over(twist: usize, flip: usize, slice: usize, limit: usize) -> bool {
    unsafe {
        if *PRUNE_ST.get_unchecked(slice*2187+twist) as usize > limit { return true; }
        if *PRUNE_SF.get_unchecked(slice*2048+flip) as usize > limit { return true; }
        if USE_TF && *PRUNE_TF.get_unchecked(twist*2048+flip) as usize > limit { return true; }
        false
    }
}
#[inline] fn h2(cp: usize, ep: usize, sp: usize) -> usize {
    unsafe {
        let a = *PRUNE_CS.get_unchecked(cp*24+sp) as usize;
        let b = *PRUNE_ES.get_unchecked(ep*24+sp) as usize;
        if a>b {a} else {b}
    }
}
#[inline] fn h2_over(cp: usize, ep: usize, sp: usize, limit: usize) -> bool {
    unsafe {
        if *PRUNE_CS.get_unchecked(cp*24+sp) as usize > limit { return true; }
        if *PRUNE_ES.get_unchecked(ep*24+sp) as usize > limit { return true; }
        false
    }
}


// allowed phase1 moves by prev_face+1 (0 = none, 1..6 = U..B): no same face, opposite only canonical order
const fn allowed_table() -> ([[u8;18];7],[usize;7]) {
    let mut tab = [[0u8;18];7]; let mut cnt = [0usize;7];
    let mut pf = 0usize;
    while pf < 7 {
        let prev: i32 = pf as i32 - 1;
        let mut m = 0usize;
        while m < 18 {
            let face = (m/3) as i32;
            if face != prev && face != prev - 3 { tab[pf][cnt[pf]] = m as u8; cnt[pf] += 1; }
            m += 1;
        }
        pf += 1;
    }
    (tab,cnt)
}
const ALLOWED: ([[u8;18];7],[usize;7]) = allowed_table();
const fn allowed2_table() -> ([[u8;10];7],[usize;7]) {
    let moves = [0usize,1,2,9,10,11,4,13,7,16];
    let mut tab = [[0u8;10];7]; let mut cnt = [0usize;7];
    let mut pf = 0usize;
    while pf < 7 {
        let prev: i32 = pf as i32 - 1;
        let mut i = 0usize;
        while i < 10 {
            let face = (moves[i]/3) as i32;
            if face != prev && face != prev - 3 { tab[pf][cnt[pf]] = i as u8; cnt[pf] += 1; }
            i += 1;
        }
        pf += 1;
    }
    (tab,cnt)
}
const ALLOWED2: ([[u8;10];7],[usize;7]) = allowed2_table();

// ---- search ----
pub struct Search {
    pub nodes: u64, pub cap: u64, pub aborted: bool,
    pub path: [u8;32], pub sol: [u8;32], pub sol_len: usize,
    pub order_by_h: bool, pub expand_g1: bool, pub seed: u32, pub endpoints: u64, pub p2calls: u64, pub p2nodes: u64, pub h2sum: u64,
}
impl Search {
    pub fn new(cap: u64) -> Self { Search { nodes:0, cap, aborted:false, path:[0;32], sol:[0;32], sol_len:0, order_by_h:false, expand_g1:true, seed:0, endpoints:0, p2calls:0, p2nodes:0, h2sum:0 } }
    fn phase2(&mut self, rem: usize, cp: usize, ep: usize, sp: usize, prev_face: i32, depth: usize) -> bool {
        if cp==0 && ep==0 && sp==0 {
            self.sol = self.path; self.sol_len = depth; return true;
        }
        if rem==0 { return false; }
        self.nodes += 1; if self.nodes > self.cap { self.aborted = true; return false; }
        unsafe {
            let pf = (prev_face+1) as usize;
            let cnt = ALLOWED2.1[pf];
            // candidates: (h, slot, ncp, nep, nsp)
            let mut cand = [(0usize,0usize,0usize,0usize,0usize);10];
            let mut nc = 0usize;
            for i in 0..cnt {
                let slot = *ALLOWED2.0.get_unchecked(pf).get_unchecked(i) as usize;
                let ncp = *CP_MOVE.get_unchecked(cp).get_unchecked(slot) as usize;
                let nep = *EP_MOVE.get_unchecked(ep).get_unchecked(slot) as usize;
                let nsp = *SP_MOVE.get_unchecked(sp).get_unchecked(slot) as usize;
                let h = h2(ncp,nep,nsp);
                if h > rem-1 { continue; }
                cand[nc] = (h, slot, ncp, nep, nsp); nc += 1;
            }
            // heuristic-ordered children: measured fewer nodes, better endpoints
            for a in 1..nc { let mut b = a; while b > 0 && cand[b].0 < cand[b-1].0 { cand.swap(b,b-1); b -= 1; } }
            for i in 0..nc {
                let (_, slot, ncp, nep, nsp) = cand[i];
                let m = PHASE2_MOVES[slot];
                self.path[depth] = m as u8;
                if self.phase2(rem-1, ncp, nep, nsp, (m/3) as i32, depth+1) { return true; }
                if self.aborted { return false; }
            }
        }
        false
    }
    // total-bound search: find solution length <= d_total.
    // Iterate exact phase1 depth d1 (strong h1 pruning), phase2 gets the rest.
    pub fn search_total(&mut self, cube: &Cubie, d_total: usize) -> bool {
        let twist = twist_of(cube); let flip = flip_of(cube); let slice = slice_of(cube);
        let max_d1 = core::cmp::min(d_total, unsafe { MAX_D1 });
        for d1 in h1(twist,flip,slice)..=max_d1 {
            if self.phase1_exact(cube, 0, d1, d_total, twist, flip, slice, -1) { return true; }
            if self.aborted { return false; }
        }
        false
    }
    fn phase1_exact(&mut self, cube: &Cubie, depth: usize, d1: usize, d_total: usize, twist: usize, flip: usize, slice: usize, prev_face: i32) -> bool {
        self.nodes += 1; if self.nodes > self.cap { self.aborted = true; return false; }
        if depth == d1 {
            if twist==0 && flip==0 && slice==unsafe{SLICE_GOAL} {
                let mut c = *cube;
                for i in 0..depth { c = apply_move(&c, self.path[i] as usize); }
                let cp = perm_rank(&c.cp);
                let ep = perm_rank(&c.ep[0..8]);
                let sp = perm_rank(&[c.ep[8]-8,c.ep[9]-8,c.ep[10]-8,c.ep[11]-8]);
                self.endpoints += 1; self.h2sum += h2(cp,ep,sp) as u64;
                if depth + h2(cp,ep,sp) <= d_total {
                    self.p2calls += 1; let n0 = self.nodes;
                    let r = self.phase2(d_total-depth, cp, ep, sp, prev_face, depth);
                    self.p2nodes += self.nodes - n0;
                    if r { return true; }
                }
            }
            return false;
        }
        let limit = d1 - depth - 1;
        unsafe {
            let pf = (prev_face+1) as usize;
            let cnt = ALLOWED.1[pf];
            for i in 0..cnt {
                let m = *ALLOWED.0.get_unchecked(pf).get_unchecked(i) as usize;
                let ns = *SLICE_MOVE.get_unchecked(slice).get_unchecked(m) as usize;
                let nt = *TWIST_MOVE.get_unchecked(twist).get_unchecked(m) as usize;
                if H1_MODE!=2 && H1_MODE!=3 && *PRUNE_ST.get_unchecked(ns*2187+nt) as usize > limit { continue; }
                let nf = *FLIP_MOVE.get_unchecked(flip).get_unchecked(m) as usize;
                if H1_MODE!=1 && H1_MODE!=3 && *PRUNE_SF.get_unchecked(ns*2048+nf) as usize > limit { continue; }
                if (USE_TF || H1_MODE==3) && *PRUNE_TF.get_unchecked(nt*2048+nf) as usize > limit { continue; }
                self.path[depth] = m as u8;
                if self.phase1_exact(cube, depth+1, d1, d_total, nt, nf, ns, (m/3) as i32) { return true; }
                if self.aborted { return false; }
            }
        }
        false
    }

    // single-pass probe: enumerate phase1 endpoints by d1, phase2 bound = best-1-d1 (dynamic best)
    pub fn probe(&mut self, cube: &Cubie, best_len: &mut usize) -> bool {
        let twist = twist_of(cube); let flip = flip_of(cube); let slice = slice_of(cube);
        let h = h1(twist,flip,slice);
        let order = [9usize,10,8,11,7,12,6,13,14,5,15];
        let mut improved = false;
        for &d1 in order.iter() {
            if d1 < h || d1 > unsafe{MAX_D1} { continue; }
            if d1 + 6 >= *best_len { continue; }
            if self.probe_exact(cube, 0, d1, best_len, twist, flip, slice, -1) { improved = true; }
            if self.aborted { break; }
        }
        improved
    }
    fn probe_exact(&mut self, cube: &Cubie, depth: usize, d1: usize, best_len: &mut usize, twist: usize, flip: usize, slice: usize, prev_face: i32) -> bool {
        self.nodes += 1; if self.nodes > self.cap { self.aborted = true; return false; }
        if depth == d1 {
            if twist==0 && flip==0 && slice==unsafe{SLICE_GOAL} {
                let mut c = *cube;
                for i in 0..depth { c = apply_move(&c, self.path[i] as usize); }
                let cp = perm_rank(&c.cp);
                let ep = perm_rank(&c.ep[0..8]);
                let sp = perm_rank(&[c.ep[8]-8,c.ep[9]-8,c.ep[10]-8,c.ep[11]-8]);
                self.endpoints += 1; self.h2sum += h2(cp,ep,sp) as u64;
                if *best_len > depth + 1 && depth + h2(cp,ep,sp) < *best_len {
                    self.p2calls += 1; let n0 = self.nodes;
                    let r = self.phase2(*best_len-1-depth, cp, ep, sp, prev_face, depth);
                    self.p2nodes += self.nodes - n0;
                    if r { *best_len = self.sol_len; return true; }
                }
            }
            return false;
        }
        let limit = d1 - depth - 1;
        let mut improved = false;
        unsafe {
            let pf = (prev_face+1) as usize;
            let cnt = ALLOWED.1[pf];
            let rot = if self.seed==0 {0} else { ((twist as u32).wrapping_mul(2654435761) ^ (flip as u32).wrapping_mul(40503) ^ (slice as u32).wrapping_mul(65599) ^ self.seed.wrapping_mul(2246822519)) as usize % cnt };
            // candidates: (h, m, nt, nf, ns)
            let mut cand = [(0usize,0usize,0usize,0usize,0usize);18];
            let mut nc = 0usize;
            for ii in 0..cnt {
                let i = (ii+rot)%cnt;
                let m = *ALLOWED.0.get_unchecked(pf).get_unchecked(i) as usize;
                let ns = *SLICE_MOVE.get_unchecked(slice).get_unchecked(m) as usize;
                let nt = *TWIST_MOVE.get_unchecked(twist).get_unchecked(m) as usize;
                if H1_MODE!=2 && H1_MODE!=3 && *PRUNE_ST.get_unchecked(ns*2187+nt) as usize > limit { continue; }
                let nf = *FLIP_MOVE.get_unchecked(flip).get_unchecked(m) as usize;
                if H1_MODE!=1 && H1_MODE!=3 && *PRUNE_SF.get_unchecked(ns*2048+nf) as usize > limit { continue; }
                if (USE_TF || H1_MODE==3) && *PRUNE_TF.get_unchecked(nt*2048+nf) as usize > limit { continue; }
                let h = h1(nt,nf,ns);
                cand[nc] = (h, m, nt, nf, ns); nc += 1;
            }
            for a in 1..nc { let mut b = a; while b > 0 && cand[b].0 < cand[b-1].0 { cand.swap(b,b-1); b -= 1; } }
            for i in 0..nc {
                let (_, m, nt, nf, ns) = cand[i];
                self.path[depth] = m as u8;
                if self.probe_exact(cube, depth+1, d1, best_len, nt, nf, ns, (m/3) as i32) { improved = true; }
                if self.aborted { return improved; }
            }
        }
        improved
    }
    // quick incumbent: shortest phase1 to G1 (first endpoint), then optimal phase2 for it
    pub fn quick_solve(&mut self, cube: &Cubie) -> bool {
        let twist = twist_of(cube); let flip = flip_of(cube); let slice = slice_of(cube);
        for d1 in h1(twist,flip,slice)..=12 {
            if self.phase1_first(cube, 0, d1, twist, flip, slice, -1) { return true; }
            if self.aborted { return false; }
        }
        false
    }
    fn phase1_first(&mut self, cube: &Cubie, depth: usize, d1: usize, twist: usize, flip: usize, slice: usize, prev_face: i32) -> bool {
        self.nodes += 1; if self.nodes > self.cap { self.aborted = true; return false; }
        if depth == d1 {
            if twist==0 && flip==0 && slice==unsafe{SLICE_GOAL} {
                let mut c = *cube;
                for i in 0..depth { c = apply_move(&c, self.path[i] as usize); }
                let cp = perm_rank(&c.cp); let ep = perm_rank(&c.ep[0..8]);
                let sp = perm_rank(&[c.ep[8]-8,c.ep[9]-8,c.ep[10]-8,c.ep[11]-8]);
                for d2 in h2(cp,ep,sp)..=18 {
                    if self.phase2(d2, cp, ep, sp, prev_face, depth) { return true; }
                    if self.aborted { return false; }
                }
            }
            return false;
        }
        let limit = d1 - depth - 1;
        unsafe {
            let pf = (prev_face+1) as usize;
            let cnt = ALLOWED.1[pf];
            for i in 0..cnt {
                let m = *ALLOWED.0.get_unchecked(pf).get_unchecked(i) as usize;
                let ns = *SLICE_MOVE.get_unchecked(slice).get_unchecked(m) as usize;
                let nt = *TWIST_MOVE.get_unchecked(twist).get_unchecked(m) as usize;
                if H1_MODE!=2 && H1_MODE!=3 && *PRUNE_ST.get_unchecked(ns*2187+nt) as usize > limit { continue; }
                let nf = *FLIP_MOVE.get_unchecked(flip).get_unchecked(m) as usize;
                if H1_MODE!=1 && H1_MODE!=3 && *PRUNE_SF.get_unchecked(ns*2048+nf) as usize > limit { continue; }
                self.path[depth] = m as u8;
                if self.phase1_first(cube, depth+1, d1, nt, nf, ns, (m/3) as i32) { return true; }
                if self.aborted { return false; }
            }
        }
        false
    }
}

// views: 0 id, 1 inv, 2 rotZ+90, 3 rotZ+90+inv, 4 rotX+90, 5 rotX+90+inv
pub fn view_cube(cube: &Cubie, view: usize) -> Cubie {
    match view {
        0 => *cube,
        1 => inverse_cubie(cube),
        2 => rotate_cubie(cube, 2, 1),
        3 => inverse_cubie(&rotate_cubie(cube, 2, 1)),
        4 => rotate_cubie(cube, 0, 1),
        _ => inverse_cubie(&rotate_cubie(cube, 0, 1)),
    }
}
pub fn unview_solution(sol: &[u8], view: usize, out: &mut [u8;32]) -> usize {
    let mut tmp = [0u8;32]; let mut n = sol.len();
    for i in 0..n { tmp[i] = sol[i]; }
    if view % 2 == 1 {
        // un-inverse: reverse + invert power
        let mut t2 = [0u8;32];
        for i in 0..n { let m = tmp[n-1-i] as usize; t2[i] = ((m/3)*3 + (2 - m%3)) as u8; }
        tmp = t2;
    }
    if view >= 2 {
        let axis = if view < 4 { 2 } else { 0 };
        for i in 0..n {
            let m = tmp[i] as usize;
            // solution face in rotated cube -> original face = inverse rotation
            let orig_face = rotated_face(m/3, axis, -1);
            tmp[i] = (orig_face*3 + m%3) as u8;
        }
    }
    for i in 0..n { out[i] = tmp[i]; }
    n
}

pub static mut EXPAND_G1: bool = true;
pub static mut MAX_D1: usize = 99;
pub struct Config {
    pub cap_per_view: u64,   // node cap per view per target depth
    pub rounds: usize,       // improvement rounds over cubes (budget multiplier passes)
    pub order_by_h: bool,
    pub expand_g1: bool,
    pub views: usize,        // 1,2,4,6
    pub min_depth: usize,
}
impl Default for Config {
    fn default() -> Self { Config { cap_per_view: 2_000_000, rounds: 1, order_by_h: false, expand_g1: true, views: 6, min_depth: 13 } }
}

pub fn incumbent_cube(cube: &Cubie, cfg: &Config, total_nodes: &mut u64) -> ([u8;32], usize) {
    let mut best = [0u8;32]; let mut best_len = 99usize;
    for view in 0..cfg.views {
        let vc = view_cube(cube, view);
        let mut s = Search::new(5_000_000);
        s.order_by_h = cfg.order_by_h; s.expand_g1 = cfg.expand_g1;
        if s.quick_solve(&vc) {
            let mut out = [0u8;32];
            let n = unview_solution(&s.sol[0..s.sol_len], view, &mut out);
            if n < best_len { best = out; best_len = n; }
        }
        *total_nodes += s.nodes;
    }
    (best, best_len)
}
pub fn probe_round(cube: &Cubie, cfg: &Config, best: &mut [u8;32], best_len: &mut usize, cap: u64, seed_base: u32, total_nodes: &mut u64) {
    for view in 0..cfg.views {
        if *best_len <= 15 { break; }
        let vc = view_cube(cube, view);
        let mut s = Search::new(cap);
        s.order_by_h = cfg.order_by_h; s.expand_g1 = cfg.expand_g1; s.seed = seed_base + view as u32 + 1;
        let mut bl = *best_len;
        if s.probe(&vc, &mut bl) {
            let mut out = [0u8;32];
            let n = unview_solution(&s.sol[0..s.sol_len], view, &mut out);
            if n < *best_len { *best = out; *best_len = n; }
        }
        *total_nodes += s.nodes;
    }
}
// Set-level worst-gap allocation: incumbent all, probe all, extra rounds only for worst cubes.
pub fn solve_set(cubes: &[Cubie;10], cfg: &Config, total_nodes: &mut u64) -> [([u8;32], usize);10] {
    let mut out = [([0u8;32], 99usize);10];
    for i in 0..10 { out[i] = incumbent_cube(&cubes[i], cfg, total_nodes); }
    for r in 0..cfg.rounds {
        for i in 0..10 {
            let (mut b, mut bl) = out[i];
            probe_round(&cubes[i], cfg, &mut b, &mut bl, cfg.cap_per_view, (r*6) as u32, total_nodes);
            out[i] = (b, bl);
        }
    }
    let extra: [(u64, usize, u32);4] = [
        (cfg.cap_per_view*2, 19, 100), (cfg.cap_per_view*2, 19, 200),
        (cfg.cap_per_view*4, 18, 300), (cfg.cap_per_view*4, 18, 400),
    ];
    for (cap, thresh, seed) in extra {
        for i in 0..10 {
            if out[i].1 < thresh { continue; }
            let (mut b, mut bl) = out[i];
            probe_round(&cubes[i], cfg, &mut b, &mut bl, cap, seed, total_nodes);
            out[i] = (b, bl);
        }
    }
    out
}
// Solve one cube: incumbent first (all views quick), then descending target search.
pub fn solve_cube(cube: &Cubie, cfg: &Config, total_nodes: &mut u64) -> ([u8;32], usize) {
    let mut best = [0u8;32]; let mut best_len = 99usize;
    // incumbent from each view quick solve (cheap)
    for view in 0..cfg.views {
        let vc = view_cube(cube, view);
        let mut s = Search::new(5_000_000);
        s.order_by_h = cfg.order_by_h; s.expand_g1 = cfg.expand_g1;
        if s.quick_solve(&vc) {
            let mut out = [0u8;32];
            let n = unview_solution(&s.sol[0..s.sol_len], view, &mut out);
            if n < best_len { best = out; best_len = n; }
        }
        *total_nodes += s.nodes;
    }

    if unsafe{PREMOVE} > 0 {
        fn enum_pre(cube: &Cubie, depth: usize, maxd: usize, prev_face: i32, path: &mut [u8;8],
                    best: &mut [u8;32], best_len: &mut usize, total_nodes: &mut u64, budget: &mut u64) {
            if *budget == 0 { return; }
            if depth == maxd {
                let mut s = Search::new(200_000);
                if s.quick_solve(cube) {
                    let total = maxd + s.sol_len;
                    if total < *best_len {
                        *best_len = total;
                        for i in 0..maxd { best[i] = path[i]; }
                        for i in 0..s.sol_len { best[maxd+i] = s.sol[i]; }
                    }
                }
                *total_nodes += s.nodes;
                *budget = budget.saturating_sub(s.nodes);
                return;
            }
            for m in 0..18usize {
                let face = (m/3) as i32;
                if face == prev_face || face == prev_face - 3 { continue; }
                path[depth] = m as u8;
                let nc = apply_move(cube, m);
                enum_pre(&nc, depth+1, maxd, face, path, best, best_len, total_nodes, budget);
                if *budget == 0 { return; }
            }
        }
        let mut budget = cfg.cap_per_view * 6;
        let mut path = [0u8;8];
        enum_pre(cube, 0, unsafe{PREMOVE}, -1, &mut path, &mut best, &mut best_len, total_nodes, &mut budget);
    }
    // improvement: single-pass probe per view, rounds multiply cap
    let mut cap = cfg.cap_per_view;
    for _round in 0..cfg.rounds {
        for view in 0..cfg.views {
            let vc = view_cube(cube, view);
            let mut s = Search::new(cap);
            s.order_by_h = cfg.order_by_h; s.expand_g1 = cfg.expand_g1; s.seed = (_round*6+view+1) as u32;
            let mut bl = best_len;
            if s.probe(&vc, &mut bl) {
                let mut out = [0u8;32];
                let n = unview_solution(&s.sol[0..s.sol_len], view, &mut out);
                if n < best_len { best = out; best_len = n; }
            }
            *total_nodes += s.nodes;
            #[cfg(not(target_arch="wasm32"))] eprintln!("probe view={} cap={} nodes={} endpoints={} p2calls={} best={} aborted={}", view, cap, s.nodes, s.endpoints, s.p2calls, best_len, s.aborted);
        }
        if cfg.rounds==1 { cap = cap.saturating_mul(4); }
    }
    // G1-sandwich premove tails: depth-1 premove + probe on the premoved cube,
    // all 6 views, small deterministic cap per premove/view (measured +8.4k fresh).
    premove_pass(cube, cfg, &mut best, &mut best_len, total_nodes);
    (best, best_len)
}
pub fn premove_pass(cube: &Cubie, cfg: &Config, best: &mut [u8;32], best_len: &mut usize, total_nodes: &mut u64) {
    if *best_len > 16 {
        for m in 0..18usize {
            let pc = apply_move(cube, m);
            for view in 0..cfg.views {
                let vc = view_cube(&pc, view);
                let mut s = Search::new(25_000);
                s.expand_g1 = cfg.expand_g1; s.seed = 1000 + (m*6+view) as u32;
                let mut bl = *best_len - 1;
                if s.probe(&vc, &mut bl) && bl + 1 < *best_len {
                    let mut out = [0u8;32];
                    let n = unview_solution(&s.sol[0..s.sol_len], view, &mut out);
                    if n + 1 < *best_len {
                        best[0] = m as u8;
                        best[1..1+n].copy_from_slice(&out[..n]);
                        *best_len = n + 1;
                    }
                }
                *total_nodes += s.nodes;
            }
            if *best_len <= 16 { break; }
        }
    }
}

// ---- WASM interface ----
// memory layout: input 10*54 facelet bytes (values 0..5) at IN_PTR, output 10*33 bytes (len + moves) at OUT_PTR
static mut IN_BUF: [u8;540] = [0;540];
static mut OUT_BUF: [u8;330] = [0;330];
#[cfg(target_arch = "wasm32")]
#[no_mangle] pub extern "C" fn in_ptr() -> *mut u8 { unsafe { (&raw mut IN_BUF) as *mut u8 } }
#[cfg(target_arch = "wasm32")]
#[no_mangle] pub extern "C" fn out_ptr() -> *const u8 { unsafe { (&raw const OUT_BUF) as *const u8 } }
#[cfg(target_arch = "wasm32")]
#[no_mangle] pub extern "C" fn solve_all(cap_per_view: u32, rounds: u32, order_by_h: u32, views: u32) {
    init_tables();
    let cfg = Config { cap_per_view: cap_per_view as u64, rounds: rounds as usize,
        order_by_h: order_by_h != 0, expand_g1: true, views: views as usize, min_depth: 13 };
    unsafe {
        for i in 0..10 {
            let mut f = [0u8;54];
            for j in 0..54 { f[j] = IN_BUF[i*54+j]; }
            let cube = parse_facelets(&f);
            let mut nodes = 0u64;
            let (sol, n) = solve_cube(&cube, &cfg, &mut nodes);
            OUT_BUF[i*33] = n as u8;
            for j in 0..n { OUT_BUF[i*33+1+j] = sol[j]; }
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    // native test harness: args: cap rounds order views ; stdin lines = facelet strings (letters)
    let args: Vec<String> = std::env::args().collect();
    let cap: u64 = args.get(1).map(|s| s.parse().unwrap()).unwrap_or(2_000_000);
    let rounds: usize = args.get(2).map(|s| s.parse().unwrap()).unwrap_or(1);
    let order: bool = args.get(3).map(|s| s=="1").unwrap_or(false);
    let views: usize = args.get(4).map(|s| s.parse().unwrap()).unwrap_or(6);
    if args.get(5).map(|s| s=="notf").unwrap_or(false) { unsafe { USE_TF = false; } }
    if args.get(6).map(|s| s=="nog1").unwrap_or(false) { unsafe { EXPAND_G1 = false; } }
    if let Some(v)=args.get(7) { unsafe { MAX_D1 = v.parse().unwrap(); } }
    if let Some(v)=args.get(8) { unsafe { H1_MODE = v.parse().unwrap(); if H1_MODE==3 { USE_TF=true; } } }
    if let Some(v)=args.get(9) { unsafe { PREMOVE = v.parse().unwrap(); } }
    let t0 = std::time::Instant::now();
    init_tables();
    eprintln!("init_ms={}", t0.elapsed().as_millis());
    let cfg = Config { cap_per_view: cap, rounds, order_by_h: order, expand_g1: unsafe{EXPAND_G1}, views, min_depth: 13 };
    let faces = "URFDLB";
    let mut total_nodes = 0u64;
    for line in std::io::stdin().lines() {
        let line = line.unwrap();
        let line = line.trim();
        if line.len() < 54 { continue; }
        let mut f = [0u8;54];
        for (i,ch) in line.chars().take(54).enumerate() { f[i] = faces.find(ch).unwrap() as u8; }
        let cube = parse_facelets(&f);
        let t = std::time::Instant::now();
        let mut nodes = 0u64;
        let (sol, n) = solve_cube(&cube, &cfg, &mut nodes);
        total_nodes += nodes;
        // verify
        let mut c = cube;
        for i in 0..n { c = apply_move(&c, sol[i] as usize); }
        let ok = c.is_solved();
        let names: Vec<String> = (0..n).map(|i| {
            let m = sol[i] as usize;
            format!("{}{}", &faces[m/3..m/3+1], ["","2","'"][m%3])
        }).collect();
        println!("{} {} nodes={} ms={} ok={}", n, names.join(" "), nodes, t.elapsed().as_millis(), ok);
    }
    eprintln!("total_nodes={} total_ms={}", total_nodes, t0.elapsed().as_millis());
}
