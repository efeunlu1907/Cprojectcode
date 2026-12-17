/*
 * ============================================================================
 *  vmsim_aciklama.c  -  VMSim'in AÇIKLAMALI çalışma kopyası
 * ============================================================================
 *  Bu dosya çalışmak içindir, TESLİM EDİLECEK DOSYA DEĞİLDİR (teslim: vmsim.c).
 *  Kod satırları vmsim.c ile birebir aynıdır; sadece Türkçe yorumlar eklendi.
 *  Aynı şekilde derlenir:  gcc -Wall -O2 vmsim_aciklama.c -o vmsim
 *
 *  Bölümler                                              Bellek yönetimindeki rolü
 *  -------------------------------------------------------------------------------
 *   0. Kütüphaneler                                       yardımcı
 *   1. Sabitler                                           makinenin boyutları
 *   2. Veri yapıları                                      PTE, frame, TLB kayıtları
 *   3. Global durum                                       "donanım" + işletim sistemi tabloları
 *   4. init_backing                                       diski (backing store) doldurur
 *   5. get_pte                     <== ÇEKİRDEK           iki seviyeli sayfa tablosu
 *   6. tlb_lookup/insert/remove    <== ÇEKİRDEK           TLB (çeviri önbelleği)
 *   7. find_free_frame                                    boş frame listesi
 *   8. choose_victim               <== ÇEKİRDEK           FIFO / LRU / CLOCK
 *   9. evict_frame                 <== ÇEKİRDEK           tahliye + write-back
 *  10. load_page                   <== ÇEKİRDEK           diskten belleğe yükleme
 *  11. handle_page_fault           <== ÇEKİRDEK           page fault servisi
 *  12. do_access                   <== KALP               bir erişimin 5 adımı
 *  13. dump_page_table/tlb/frames                         PT, TLB, FRAMES komutları
 *  14. free_page_tables                                   program sonu temizlik
 *  15. parse_decimal/parse_address (hazır kod)            sayı/adres doğrulama
 *  16. execute_line                (hazır kod)            bir trace satırını yürütme
 *  17. main                        (hazır kod)            argümanlar, okuma döngüsü, STATS
 * ============================================================================
 */

/* ===================== BÖLÜM 0: KÜTÜPHANELER ================================
 * stdio.h  : printf, fprintf, fopen, fgets, fclose   (giriş / çıkış)
 * stdlib.h : calloc, free, exit                      (dinamik bellek)
 * string.h : memcpy, strcmp, strtok, strlen          (bellek kopyalama, metin)
 * Ödev sadece C standart kütüphanesine izin veriyor (işletim sistemine özel API yok).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ===================== BÖLÜM 1: SABİTLER ====================================
 * Simüle edilen makinenin boyutları.
 */
#define PAGE_SIZE     256   /* sayfa = frame = 256 byte = 2^8 -> offset 8 bit (slayttaki n = 8)   */
#define NUM_PIDS      16    /* process id'leri 0..15                                               */
#define OUTER_ENTRIES 16    /* dış tablo 16 giriş: vpn'in üst 4 biti ile indekslenir (p1)          */
#define INNER_ENTRIES 16    /* iç tablo 16 PTE:   vpn'in alt 4 biti ile indekslenir (p2)           */
#define MAX_FRAMES    256   /* frames argümanının üst sınırı                                       */
#define MAX_TLB       32    /* tlb-size argümanının üst sınırı                                     */
#define MAX_LINE      1024  /* trace'ten okunan bir satırın tampon boyutu                          */

/* Komut satırındaki politika adı main'de bu sayılardan birine çevrilir: FIFO=0, LRU=1, CLOCK=2 */
enum { POLICY_FIFO, POLICY_LRU, POLICY_CLOCK };

/* ===================== BÖLÜM 2: VERİ YAPILARI ===============================
 * Bellek yöneticisinin tuttuğu kayıtlar.
 */

/* PTE (Page Table Entry): bir sanal sayfanın nerede olduğunu söyleyen kayıt. */
typedef struct {
    int valid;          /* slayttaki valid-invalid bit: 1 = sayfa bellekte, 0 = değil (erişilirse page fault) */
    int dirty;          /* slayttaki modify bit: sayfa yüklendikten sonra yazıldı mı? (write-back kararı)    */
    int frame;          /* sayfa hangi frame'de (sadece valid = 1 iken anlamlı)                              */
} PTE;

/* İç tablo: 16 PTE'lik bir blok. Gerektiğinde calloc ile heap'te açılır (demand). */
typedef struct {
    PTE entry[INNER_ENTRIES];
} InnerTable;

/* Frame tablosu kaydı: fiziksel bir frame'in şu an kime ait olduğu.
 * Kurban seçimi PTE'lere değil bu tabloya bakarak yapılır; bu yüzden her frame
 * "içimde hangi (pid, vpn) var" bilgisini tutar (frame -> sayfa yönü).          */
typedef struct {
    int used;           /* 1 = frame dolu, 0 = boş                                    */
    int pid;            /* içindeki sayfanın sahibi process                           */
    int vpn;            /* içindeki sayfanın sanal sayfa numarası                     */
    long load_tick;     /* sayfanın yüklendiği zaman  -> FIFO bunu kullanır           */
    long last_used;     /* son erişim zamanı           -> LRU bunu kullanır           */
    int ref;            /* reference bit               -> CLOCK bunu kullanır         */
} Frame;

/* TLB slotu: (pid, vpn) -> frame çevirisinin önbelleği. */
typedef struct {
    int valid;          /* slot dolu mu                                                       */
    int pid;            /* slayttaki ASID: process'i ayırt eder, bu yüzden TLB hiç flush edilmez */
    int vpn;
    int frame;
    long last_used;     /* TLB dolunca LRU ile hangi slotun gideceğine karar vermek için      */
} TLBEntry;

/* Page fault'ta kimin tahliye edildiğini do_access'e taşıyan küçük kayıt
 * (çıktıdaki "evict=pid:0xVV [writeback]" kısmı buradan yazılır). */
typedef struct {
    int evicted;        /* 1 = bu fault için bir sayfa atıldı              */
    int ev_pid;         /* atılan sayfanın process'i                       */
    int ev_vpn;         /* atılan sayfanın vpn'i                           */
    int writeback;      /* 1 = atılan sayfa dirty idi, diske geri yazıldı  */
} FaultInfo;

/* ===================== BÖLÜM 3: GLOBAL DURUM ================================
 * Simülasyonun "donanımı" ve işletim sisteminin tabloları. Global değişkenler
 * C'de sıfırla başlar: tüm pointer'lar NULL, tüm TLB slotları valid = 0.
 */
unsigned char backing[NUM_PIDS][256][PAGE_SIZE];   /* DİSK (backing store / swap): her process'in 256 sayfası, 16*256*256 = 1 MB */
InnerTable *outer_table[NUM_PIDS][OUTER_ENTRIES];  /* her process'in DIŞ tablosu; her giriş bir iç tabloyu gösterir ya da NULL */
unsigned char *memory;          /* FİZİKSEL BELLEK: num_frames * 256 byte, main'de calloc ile açılır       */
Frame *frames;                  /* FRAME TABLOSU: num_frames kayıt, main'de calloc -> hepsi used = 0 (boş)  */
TLBEntry tlb[MAX_TLB];          /* TLB: sadece ilk tlb_size slot kullanılır                                */
int num_frames;                 /* komut satırından: frame sayısı (F)                                      */
int tlb_size;                   /* komut satırından: TLB slot sayısı (T)                                    */
int policy;                     /* komut satırından: POLICY_FIFO, POLICY_LRU veya POLICY_CLOCK              */
int clock_hand;                 /* CLOCK'un ibresi, frame 0'dan başlar                                      */
long tick;                      /* mantıksal saat: her geçerli R/W'nin başında 1 artar                      */

/* STATS satırındaki sayaçlar */
long st_accesses, st_tlb_hits, st_pt_hits, st_faults;
long st_evictions, st_writebacks, st_pt_pages;

/* ===================== BÖLÜM 4: BACKING STORE BAŞLATMA (hazır kod) ==========
 * Diski doldurur: process pid'in vpn sayfasının offset'inci byte'ı
 * (17*pid + 3*vpn + offset) mod 256. Böylece okunan her değer hesaplanabilir.
 * Disk bundan sonra SADECE write-back ile değişir.
 */
void init_backing(void)
{
    int pid, vpn, off;
    for (pid = 0; pid < NUM_PIDS; pid++)
        for (vpn = 0; vpn < 256; vpn++)
            for (off = 0; off < PAGE_SIZE; off++)
                backing[pid][vpn][off] =
                    (unsigned char)((17 * pid + 3 * vpn + off) % 256);
}

/* ===================== BÖLÜM 5: SAYFA TABLOSU  <== ÇEKİRDEK =================
 * get_pte: iki seviyeli sayfa tablosunda (pid, vpn)'in PTE'sini bulur.
 * Slayt: Ch9 "Hierarchical Page Tables / Two-Level Paging".
 *   vpn (8 bit) = [ p1: üst 4 bit | p2: alt 4 bit ]
 *   p1 -> dış tablodaki giriş, p2 -> iç tablodaki PTE
 * create = 1: iç tablo yoksa AÇ (erişim yaparken).
 * create = 0: iç tablo yoksa NULL dön (sadece bakarken: tahliye, W'de dirty).
 */
PTE *get_pte(int pid, int vpn, int create)
{
    int outer = (vpn >> 4) & 0xF;   /* p1: vpn'i 4 bit sağa kaydır, üst 4 biti al. Örn: vpn 0x1B -> 0x1 */
    int inner = vpn & 0xF;          /* p2: alt 4 biti maskele.                     Örn: vpn 0x1B -> 0xB */

    if (outer_table[pid][outer] == NULL) {          /* bu bölge için iç tablo hiç açılmamış */
        if (!create)
            return NULL;                            /* sadece bakıyorduk: tablo açmadan çık */
        /* İç tabloyu ŞİMDİ aç (on-demand). calloc belleği sıfırlar -> 16 PTE'nin hepsi
         * valid = 0, dirty = 0 başlar; yani "hiçbir sayfa bellekte değil". */
        outer_table[pid][outer] = (InnerTable *)calloc(1, sizeof(InnerTable));
        if (outer_table[pid][outer] == NULL) {      /* calloc başarısız olduysa (pratikte olmaz) */
            fprintf(stderr, "Error: out of memory\n");
            exit(1);
        }
        st_pt_pages++;                              /* STATS: açılan iç tablo sayısı */
    }
    /* PTE'nin ADRESİNİ döndür: çağıran fonksiyon valid/dirty/frame'i doğrudan değiştirebilsin. */
    return &outer_table[pid][outer]->entry[inner];
}

/* ===================== BÖLÜM 6: TLB  <== ÇEKİRDEK ===========================
 * Slayt: Ch9 "Translation Look-Aside Buffer". Sayfa tablosu da bellekte olduğu için
 * her erişim aslında 2 bellek erişimi demek; TLB son çevirileri saklayıp bunu kısaltır.
 */

/* tlb_lookup: (pid, vpn) TLB'de var mı? Varsa slot numarasını, yoksa -1 döndürür.
 * Gerçek TLB tüm slotlara aynı anda bakar (associative); burada sırayla bakıyoruz. */
int tlb_lookup(int pid, int vpn)
{
    int s;
    for (s = 0; s < tlb_size; s++)
        if (tlb[s].valid && tlb[s].pid == pid && tlb[s].vpn == vpn)   /* pid de eşleşmeli (ASID) */
            return s;
    return -1;                                                          /* TLB miss */
}

/* tlb_insert: yeni çeviriyi TLB'ye koyar.
 *  1) En küçük numaralı BOŞ slotu ara.
 *  2) Boş yoksa last_used'ı EN KÜÇÜK slotu (en uzun süredir kullanılmayan, LRU) seç.
 *  3) Slotu doldur, last_used = tick. */
void tlb_insert(int pid, int vpn, int frame)
{
    int s, slot = -1;                       /* -1 = henüz slot bulunmadı */

    for (s = 0; s < tlb_size; s++) {        /* 1) ilk boş slot */
        if (!tlb[s].valid) {
            slot = s;
            break;
        }
    }
    if (slot < 0) {                         /* 2) TLB dolu: LRU slotu bul */
        slot = 0;
        for (s = 1; s < tlb_size; s++)
            if (tlb[s].last_used < tlb[slot].last_used)   /* "<" (<= değil): eşitlikte küçük numaralı slot kalır */
                slot = s;
    }

    tlb[slot].valid = 1;                    /* 3) slotu yeni çeviriyle doldur (eskisinin üzerine yazılır) */
    tlb[slot].pid = pid;
    tlb[slot].vpn = vpn;
    tlb[slot].frame = frame;
    tlb[slot].last_used = tick;
}

/* tlb_remove: (pid, vpn) TLB'de varsa o slotu geçersiz yapar.
 * Tahliyede şart: atılan sayfa TLB'de kalırsa TLB artık başka sayfanın
 * oturduğu frame'i gösterir ve yanlış veriye TLB-HIT olur. */
void tlb_remove(int pid, int vpn)
{
    int s = tlb_lookup(pid, vpn);
    if (s >= 0)
        tlb[s].valid = 0;                   /* slot boşaldı; sonraki tlb_insert onu kullanabilir */
}

/* ===================== BÖLÜM 7: BOŞ FRAME BULMA =============================
 * Slayt: Ch10 "Free-Frame List". Ayrı bir liste yerine frame tablosunu baştan
 * tarıyoruz; ilk boş frame = en küçük numaralı boş frame. Hiç yoksa -1.
 */
int find_free_frame(void)
{
    int f;
    for (f = 0; f < num_frames; f++)
        if (!frames[f].used)
            return f;
    return -1;                              /* bellek dolu -> kurban seçmek gerekecek */
}

/* ===================== BÖLÜM 8: KURBAN SEÇİMİ  <== ÇEKİRDEK =================
 * Slayt: Ch10 "Page Replacement Algorithms". Sadece TÜM frame'ler doluyken çağrılır.
 * Sadece SEÇER; sayfayı atmak evict_frame'in işidir. Lab'da değişmesi en olası yer.
 */
int choose_victim(void)
{
    int f, victim = 0;                      /* aday olarak frame 0 ile başla */

    if (policy == POLICY_FIFO) {
        /* FIFO: en ERKEN YÜKLENEN sayfa gider. Slayttaki FIFO kuyruğu yerine her frame'in
         * load_tick'i tutulur; en küçüğü kuyruğun başıdır. TLB-HIT bu değeri değiştirmez. */
        for (f = 1; f < num_frames; f++)
            if (frames[f].load_tick < frames[victim].load_tick)
                victim = f;
    } else if (policy == POLICY_LRU) {
        /* LRU: en uzun süredir KULLANILMAYAN sayfa gider. Slayttaki "counter implementation":
         * her erişimde last_used = tick yapılır (do_access), burada en küçüğü aranır. */
        for (f = 1; f < num_frames; f++)
            if (frames[f].last_used < frames[victim].last_used)
                victim = f;
    } else {
        /* CLOCK (second chance): frame'ler 0..F-1 bir çember, clock_hand ibre.
         * İbrenin altındaki frame'in ref'i 1 ise: ref = 0 yap (ikinci şans) ve ilerle.
         * Döngü kesin biter: en kötü ihtimalle bir tur sonra hepsinin ref'i 0 olur. */
        while (frames[clock_hand].ref) {
            frames[clock_hand].ref = 0;
            clock_hand = (clock_hand + 1) % num_frames;   /* % ile son frame'den 0'a sarar */
        }
        victim = clock_hand;                              /* ref = 0 olan ilk frame kurban */
        clock_hand = (clock_hand + 1) % num_frames;       /* ibre kurbanın bir sonrasına geçer */
    }
    return victim;
}

/* ===================== BÖLÜM 9: TAHLİYE  <== ÇEKİRDEK =======================
 * Slayt: Ch10 "Basic Page Replacement" -> "Write victim frame to disk if dirty".
 * Frame f'teki sayfayı bellekten çıkarır ve bunun izlerini tüm tablolardan siler.
 */
void evict_frame(int f, FaultInfo *info)
{
    int pid = frames[f].pid;                /* frame tablosundan: bu frame'deki sayfa kimin? */
    int vpn = frames[f].vpn;
    PTE *pte = get_pte(pid, vpn, 0);        /* kurbanın PTE'si (tablo zaten var; create = 0, açmaz) */

    info->evicted = 1;                      /* çıktı için "evict=pid:0xVV" bilgisini kaydet */
    info->ev_pid = pid;
    info->ev_vpn = vpn;
    info->writeback = 0;

    if (pte != NULL) {
        if (pte->dirty) {
            /* WRITE-BACK: sayfa bellekteyken değişti -> 256 byte'ı diske geri kopyala.
             * memcpy(hedef, kaynak, boyut): hedef = diskteki sayfa,
             * kaynak = frame f'in bellekteki başlangıcı (f * 256). */
            memcpy(backing[pid][vpn], &memory[(size_t)f * PAGE_SIZE], PAGE_SIZE);
            info->writeback = 1;
            st_writebacks++;
        }
        /* dirty değilse diskteki kopya zaten aynı: yazmadan atılır (modify bit'in amacı). */
        pte->valid = 0;                     /* artık bellekte değil: bir sonraki erişim page fault olur */
        pte->dirty = 0;
    }

    tlb_remove(pid, vpn);                   /* TLB'deki eski çeviriyi de sil */
    frames[f].used = 0;                     /* frame boşaldı (hemen ardından load_page dolduracak) */
    st_evictions++;
}

/* ===================== BÖLÜM 10: SAYFA YÜKLEME  <== ÇEKİRDEK ================
 * Slayt: Ch10 "Steps in Handling Page Fault" -> sayfayı diskten frame'e getir,
 * tabloları güncelle (valid = v).
 */
void load_page(int pid, int vpn, int f)
{
    PTE *pte = get_pte(pid, vpn, 1);        /* istenen sayfanın PTE'si (do_access zaten açtı) */

    /* Disk -> bellek: sayfanın 256 byte'ını frame f'e kopyala. */
    memcpy(&memory[(size_t)f * PAGE_SIZE], backing[pid][vpn], PAGE_SIZE);

    pte->valid = 1;                         /* sayfa artık bellekte */
    pte->dirty = 0;                         /* diskle aynı, henüz değişmedi */
    pte->frame = f;                         /* nerede olduğunu kaydet */

    frames[f].used = 1;                     /* frame tablosu: frame f artık dolu ve sahibi (pid, vpn) */
    frames[f].pid = pid;
    frames[f].vpn = vpn;
    frames[f].load_tick = tick;             /* FIFO için yüklenme zamanı */
    frames[f].last_used = tick;
    frames[f].ref = 0;                      /* do_access'in 5. adımı hemen 1 yapacak */
}

/* ===================== BÖLÜM 11: PAGE FAULT SERVİSİ  <== ÇEKİRDEK ===========
 * Page fault'u baştan sona çözer ve sayfanın yüklendiği frame'i döndürür.
 * TLB'ye ekleme burada YAPILMAZ (do_access yapar).
 */
int handle_page_fault(int pid, int vpn, FaultInfo *info)
{
    int f;

    st_faults++;
    info->evicted = 0;                      /* varsayılan: kimse atılmadı (boş frame bulunursa böyle kalır) */
    info->writeback = 0;

    f = find_free_frame();                  /* 1) boş frame var mı? */
    if (f < 0) {                            /* 2) yoksa:                                    */
        f = choose_victim();                /*    politikaya göre kurban seç                */
        evict_frame(f, info);               /*    kurbanı at (gerekirse write-back), info'yu doldur */
    }
    load_page(pid, vpn, f);                 /* 3) istenen sayfayı o frame'e yükle */
    return f;
}

/* ===================== BÖLÜM 12: ERİŞİM  <== KALP ===========================
 * Trace'teki her geçerli R/W için çağrılır; ödev kâğıdı Bölüm 5'teki 5 adımı uygular.
 * Slayt: Ch9 "Paging Hardware With TLB" akışının aynısı.
 */
void do_access(char op, int pid, int va, int value)
{
    int vpn, offset, slot, frame, pa, val;
    const char *event;                      /* çıktıya yazılacak olay: "TLB-HIT", "PT-HIT", "FAULT" */
    PTE *pte;
    FaultInfo info;

    /* ---- ADIM 1: saati ilerlet, adresi böl ---- */
    tick++;
    st_accesses++;
    vpn = (va >> 8) & 0xFF;                 /* sayfa numarası (p): 16 bitlik adresin üst 8 biti */
    offset = va & 0xFF;                     /* sayfa içi konum (d): alt 8 bit */
    info.evicted = 0;                       /* TLB-HIT / PT-HIT'te fault olmayacağı için sıfırla */
    info.writeback = 0;

    /* ---- ADIM 2: TLB'ye bak ---- */
    slot = tlb_lookup(pid, vpn);
    if (slot >= 0) {
        event = "TLB-HIT";                  /* çeviri TLB'de bulundu: sayfa tablosuna gitmeye gerek yok */
        frame = tlb[slot].frame;
        tlb[slot].last_used = tick;         /* TLB'nin kendi LRU'su için */
        st_tlb_hits++;
    } else {
        /* ---- ADIM 3: TLB miss -> sayfa tablosunda yürü ---- */
        pte = get_pte(pid, vpn, 1);         /* create = 1: iç tablo yoksa şimdi açılır */
        if (pte->valid) {
            event = "PT-HIT";               /* sayfa bellekte, çeviri sadece TLB'de yoktu */
            frame = pte->frame;
            st_pt_hits++;
        } else {
            /* ---- ADIM 4: PAGE FAULT ---- */
            event = "FAULT";
            frame = handle_page_fault(pid, vpn, &info);
        }
        tlb_insert(pid, vpn, frame);        /* PT-HIT veya FAULT sonrası çeviriyi TLB'ye koy */
    }

    /* ---- ADIM 5: erişimi gerçekten yap ---- */
    frames[frame].last_used = tick;         /* LRU: bu frame şimdi kullanıldı */
    frames[frame].ref = 1;                  /* CLOCK: reference bit = 1 */
    pa = frame * PAGE_SIZE + offset;        /* fiziksel adres = frame başlangıcı + offset */

    if (op == 'W') {
        memory[pa] = (unsigned char)value;  /* byte'ı FİZİKSEL belleğe yaz */
        /* Dirty bit sayfa tablosunda tutulur, TLB'de değil. TLB-HIT olduysa elimizde pte yok;
         * o yüzden PTE'yi buluyoruz. Tablo kesin var, create = 0 yeterli. */
        pte = get_pte(pid, vpn, 0);
        if (pte != NULL)
            pte->dirty = 1;                 /* sayfa değişti -> atılırken write-back gerekecek */
        val = value;
    } else {
        val = memory[pa];                   /* R: byte'ı fiziksel bellekten oku */
    }

    /* Erişim satırı: hex harfleri büyük, va/pa 4 hane, vpn 2 hane. */
    printf("%c pid=%d va=0x%04X pa=0x%04X val=%d %s", op, pid, va, pa, val, event);
    if (info.evicted)                       /* fault'ta biri atıldıysa: " evict=pid:0xVV [writeback]" */
        printf(" evict=%d:0x%02X%s", info.ev_pid, info.ev_vpn,
               info.writeback ? " writeback" : "");
    printf("\n");
}

/* ===================== BÖLÜM 13: DÖKÜM FONKSİYONLARI ========================
 * PT, TLB, FRAMES komutlarının çıktısı. Hiçbiri durumu DEĞİŞTİRMEZ.
 */

/* PT <pid>: sayfa tablosunu yazdırır. outer_table'a DOĞRUDAN bakar, get_pte(...,1)
 * çağırmaz; çünkü döküm asla yeni tablo açmamalı (hiç kullanılmamış process -> tables=0). */
void dump_page_table(int pid)
{
    int i, j, tables = 0;

    for (i = 0; i < OUTER_ENTRIES; i++)     /* kaç iç tablo var? (NULL olmayan dış girişler) */
        if (outer_table[pid][i] != NULL)
            tables++;

    printf("PT pid=%d tables=%d\n", pid, tables);

    for (i = 0; i < OUTER_ENTRIES; i++) {   /* i = p1 */
        if (outer_table[pid][i] == NULL)
            continue;
        for (j = 0; j < INNER_ENTRIES; j++) {   /* j = p2 */
            PTE *p = &outer_table[pid][i]->entry[j];
            if (p->valid)                   /* sadece bellekteki sayfalar listelenir */
                printf("  vpn=0x%02X frame=%d%s\n", (i << 4) | j, p->frame,   /* (p1 << 4) | p2 = vpn */
                       p->dirty ? " dirty" : "");
        }
    }
}

/* TLB: geçerli slotları slot sırasıyla yazdırır. */
void dump_tlb(void)
{
    int s;
    printf("TLB\n");
    for (s = 0; s < tlb_size; s++)
        if (tlb[s].valid)
            printf("  slot=%d pid=%d vpn=0x%02X frame=%d\n",
                   s, tlb[s].pid, tlb[s].vpn, tlb[s].frame);
}

/* FRAMES: BÜTÜN frame'leri yazdırır; boşsa "free". */
void dump_frames(void)
{
    int f;
    printf("FRAMES\n");
    for (f = 0; f < num_frames; f++) {
        if (frames[f].used)
            printf("  frame=%d pid=%d vpn=0x%02X\n", f, frames[f].pid, frames[f].vpn);
        else
            printf("  frame=%d free\n", f);
    }
}

/* ===================== BÖLÜM 14: TEMİZLİK ===================================
 * main'in sonunda çağrılır: calloc ile açılan her iç tabloyu free eder.
 * free(NULL) güvenlidir, o yüzden NULL kontrolü gerekmez.
 */
void free_page_tables(void)
{
    int pid, i;
    for (pid = 0; pid < NUM_PIDS; pid++) {
        for (i = 0; i < OUTER_ENTRIES; i++) {
            free(outer_table[pid][i]);
            outer_table[pid][i] = NULL;
        }
    }
}

/* ===================== Given code: do not change below ================ */

/* ===================== BÖLÜM 15: SAYI / ADRES DOĞRULAMA (hazır kod) =========
 * parse_decimal: 1-3 haneli, işaretsiz, [low, high] aralığında ondalık sayı; değilse -1.
 *   main'de frames/tlb-size argümanları, execute_line'da pid ve value için kullanılır.
 * parse_address: "0x"/"0X" + 1-4 hex hane; değilse -1. Sonuç 0..0xFFFF (16 bit sanal adres).
 */
int parse_decimal(const char *s, int low, int high)
{
    int i, value = 0;
    if (s == NULL || s[0] == '\0' || strlen(s) > 3)     /* boş ya da 3 haneden uzun -> geçersiz */
        return -1;
    for (i = 0; s[i] != '\0'; i++) {
        if (s[i] < '0' || s[i] > '9')                   /* rakam dışı karakter (-, + dahil) -> geçersiz */
            return -1;
        value = value * 10 + (s[i] - '0');              /* klasik metinden sayıya çevirme */
    }
    return (value >= low && value <= high) ? value : -1;
}

int parse_address(const char *s)
{
    int i, value = 0;
    size_t len = strlen(s);
    if (len < 3 || len > 6 || s[0] != '0' || (s[1] != 'x' && s[1] != 'X'))   /* "0x" + 1..4 hane = 3..6 karakter */
        return -1;
    for (i = 2; s[i] != '\0'; i++) {                    /* her hex haneyi 0..15 değerine çevir */
        char c = s[i];
        int digit;
        if (c >= '0' && c <= '9')
            digit = c - '0';
        else if (c >= 'a' && c <= 'f')
            digit = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F')
            digit = c - 'A' + 10;
        else
            return -1;
        value = value * 16 + digit;
    }
    return value;
}

/* ===================== BÖLÜM 16: BİR SATIRI YÜRÜTME (hazır kod) =============
 * Satırı boşluk/tab/\r/\n'den token'lara böler (\r sayesinde Windows satır sonları da çalışır).
 * Boş satır veya '#' ile başlayan satır: hiçbir şey yapmadan 1 (geçerli) döner.
 * Komutu ve token sayısını kontrol eder, doğruysa ilgili fonksiyonu çağırır.
 * 0 dönerse main "Error: invalid command at line n" yazar.
 */
int execute_line(char *line)
{
    char *tok[6];
    int n = 0, pid, va, value;
    char *t = strtok(line, " \t\r\n");

    while (t != NULL && n < 6) {            /* en fazla 6 token al (fazlası zaten geçersiz) */
        tok[n++] = t;
        t = strtok(NULL, " \t\r\n");
    }
    if (n == 0 || tok[0][0] == '#')         /* boş satır ya da yorum */
        return 1;

    if (strcmp(tok[0], "R") == 0 && n == 3) {           /* R <pid> <addr> */
        pid = parse_decimal(tok[1], 0, NUM_PIDS - 1);
        va = parse_address(tok[2]);
        if (pid < 0 || va < 0)
            return 0;
        do_access('R', pid, va, 0);
        return 1;
    }
    if (strcmp(tok[0], "W") == 0 && n == 4) {           /* W <pid> <addr> <value> */
        pid = parse_decimal(tok[1], 0, NUM_PIDS - 1);
        va = parse_address(tok[2]);
        value = parse_decimal(tok[3], 0, 255);
        if (pid < 0 || va < 0 || value < 0)
            return 0;
        do_access('W', pid, va, value);
        return 1;
    }
    if (strcmp(tok[0], "PT") == 0 && n == 2) {          /* PT <pid> */
        pid = parse_decimal(tok[1], 0, NUM_PIDS - 1);
        if (pid < 0)
            return 0;
        dump_page_table(pid);
        return 1;
    }
    if (strcmp(tok[0], "TLB") == 0 && n == 1) {         /* TLB */
        dump_tlb();
        return 1;
    }
    if (strcmp(tok[0], "FRAMES") == 0 && n == 1) {      /* FRAMES */
        dump_frames();
        return 1;
    }
    return 0;                                           /* bilinmeyen komut / yanlış token sayısı */
}

/* ===================== BÖLÜM 17: MAIN (hazır kod) ===========================
 * 1) Argümanları doğrula (hatada stderr + exit 1)  2) Trace'i aç (yoksa stdin)
 * 3) Fiziksel belleği ve frame tablosunu ayır     4) Diski doldur
 * 5) Satır satır oku, yürüt                        6) STATS yaz, belleği bırak
 */
int main(int argc, char *argv[])
{
    FILE *in = stdin;                       /* dosya verilmezse standart girişten oku */
    char line[MAX_LINE];
    int line_no = 0;

    if (argc != 4 && argc != 5) {           /* program adı + 3 zorunlu argüman (+ isteğe bağlı dosya) */
        fprintf(stderr, "Usage: vmsim <frames> <tlb-size> <FIFO|LRU|CLOCK> [trace-file]\n");
        return 1;
    }
    num_frames = parse_decimal(argv[1], 1, MAX_FRAMES);     /* 1..256 */
    tlb_size = parse_decimal(argv[2], 1, MAX_TLB);          /* 1..32  */
    if (strcmp(argv[3], "FIFO") == 0)
        policy = POLICY_FIFO;
    else if (strcmp(argv[3], "LRU") == 0)
        policy = POLICY_LRU;
    else if (strcmp(argv[3], "CLOCK") == 0)
        policy = POLICY_CLOCK;
    else
        policy = -1;
    if (num_frames < 0 || tlb_size < 0 || policy < 0) {
        fprintf(stderr, "Error: invalid arguments\n");
        return 1;
    }
    if (argc == 5) {
        in = fopen(argv[4], "r");
        if (in == NULL) {
            fprintf(stderr, "Error: cannot open trace file\n");
            return 1;
        }
    }

    /* Fiziksel bellek ve frame tablosu, frame sayısı belli olunca açılır.
     * calloc sıfırlar -> tüm frame'ler used = 0 (boş), ref = 0. */
    memory = (unsigned char *)calloc((size_t)num_frames, PAGE_SIZE);
    frames = (Frame *)calloc((size_t)num_frames, sizeof(Frame));
    if (memory == NULL || frames == NULL) {
        fprintf(stderr, "Error: out of memory\n");
        return 1;
    }
    init_backing();

    while (fgets(line, sizeof line, in) != NULL) {          /* her satır (boş/yorum dahil) sayılır */
        line_no++;
        if (!execute_line(line))
            printf("Error: invalid command at line %d\n", line_no);
    }
    printf("STATS accesses=%ld tlb_hits=%ld pt_hits=%ld faults=%ld "
           "evictions=%ld writebacks=%ld pt_pages=%ld\n",
           st_accesses, st_tlb_hits, st_pt_hits, st_faults, st_evictions,
           st_writebacks, st_pt_pages);

    if (in != stdin)
        fclose(in);
    free_page_tables();                     /* iç tablolar */
    free(frames);                           /* frame tablosu */
    free(memory);                           /* fiziksel bellek */
    return 0;
}
