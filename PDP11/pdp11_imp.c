/* pdp11_imp.c: DEC IMP11-A host/IMP interface simulator

   Copyright (c) 2026, Brad Fidler

   Permission is hereby granted, free of charge, to any person obtaining a
   copy of this software and associated documentation files (the "Software"),
   to deal in the Software without restriction, including without limitation
   the rights to use, copy, modify, merge, publish, distribute, sublicense,
   and/or sell copies of the Software, and to permit persons to whom the
   Software is furnished to do so, subject to the following conditions:

   The above copyright notice and this permission notice shall be included in
   all copies or substantial portions of the Software.

   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
   BRAD FIDLER BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
   IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   imp          DEC IMP11-A Host/IMP interface

   The IMP11-A is a fixed-address, dual-vector Unibus DMA interface that
   connects a PDP-11 host to a BBN 1822 IMP. It has two independent halves,
   output and input, each with its own word-count/address/status/maintenance
   register quartet, its own DMA channel, and its own interrupt vector. The
   register layout, bit assignments, and fixed CSR/vector addresses below are
   reconstructed from the DEC IMP11-A technical manual and from the SRI/NOSC
   Network UNIX V6 "imp11a" kernel driver's register-level behavior; they are
   historical hardware facts, not the driver's source text.

   The wire side reuses the H316 device family's UDP host-interface framing
   (h316_udp.c: udp_create/udp_send/udp_receive, and the PFLG_READY/PFLG_FINAL
   flag-word convention already shared by h316_hi.c and the KA10 NCP-mode IMP
   device), so this device can attach directly to an H316 IMP's "hi" port
   exactly as a KA10 host does.

   ISTAT's MASRDY bit must reflect a received peer READY (set/cleared only
   by imp_check_input() below), not mere attachment: the real "imp11a"
   kernel driver's imp_init() does `while (istat & imasrdy) sleep(...)`,
   waiting for MASRDY to clear before it will ever enable interrupts or
   send anything. An earlier revision of this file OR'd MASRDY into every
   ISTAT read whenever a link was attached, which made that real driver
   spin forever the moment the device was attached, peer or no peer; see
   docs/research/imp11a-device.md for how starting the real daemon against
   a live device surfaced this.

   Open questions, live-boot-observed so far (see imp11a-device.md):
     - No output buffer chaining (b_blkno-style continuation) has been
       observed; every guest-originated send so far, including the
       NOSC daemon's ongoing background NOP/keepalive traffic, is one
       OENDMSG-terminated buffer. Only small (2-word) messages have been
       exercised, so a large TELNET/FTP-sized transfer may still chain.
     - Input continuation now retains surplus UDP words across guest DMA
       buffers, updates IWC as the residual word count, and interrupts only
       when the current buffer fills or the message ends.  A live Network
       UNIX TELNET run exposed the earlier truncation of every host-host
       control after its four-word leader.
     - TIMOUT/error-summary handling remains untested.
     - The real driver logs a single "Phantom Out Int" (its own message
       for an output interrupt arriving while its software thinks nothing
       is active) immediately after its three startup NOPs complete, in
       every live run so far, self-looped or against a genuine external
       peer. Root cause not yet identified; harmless so far (boot and the
       daemon continue normally).
*/

#include "pdp11_defs.h"

/* Fixed register block, base 0172410, 12 words (idummy gap included) */

#define IMP_CSRBASE     0172410
#define IMP_IOLN         030

#define IMP_OWC_OFF      000                            /* output word count */
#define IMP_SPO_OFF      002                            /* output start addr */
#define IMP_OSTAT_OFF    004                            /* output status */
#define IMP_OMAINT_OFF   006                            /* output maintenance */
#define IMP_IWC_OFF      020                            /* input word count */
#define IMP_SPI_OFF      022                            /* input start addr */
#define IMP_ISTAT_OFF    024                             /* input status */
#define IMP_IMAINT_OFF   026                            /* input maintenance */

/* Status register bits, shared layout for ostat and istat unless noted */

#define IMP_GO          0000001                         /* start transfer (rw) */
#define IMP_RST         0000002                         /* reset this half (rw, self-clearing) */
#define IMP_HMASRDY     0000004                         /* (istat) pulse host-master-ready (w) */
#define IMP_OENDMSG     0000004                         /* (ostat) this buffer ends the message (rw) */
#define IMP_XMEM        0000060                         /* extended (18b) address bits 17:16 (rw) */
#define IMP_WRTENBL     0000010                         /* (istat) enable receive (rw) */
#define IMP_IENAB       0000100                         /* interrupt enable (rw) */
#define IMP_DONE        0000200                         /* (ostat) transfer complete (ro) */
#define IMP_MASRDY      0002000                         /* (istat) peer/IMP master ready (ro) */
#define IMP_ENDMSG      0004000                         /* (istat) full message received (ro) */
#define IMP_TIMOUT      0040000                         /* transfer timeout (ro) */
#define IMP_ERR         0100000                         /* error summary (ro) */

#define IMP_OSTAT_RW    (IMP_GO | IMP_RST | IMP_OENDMSG | IMP_XMEM | IMP_IENAB)
#define IMP_ISTAT_RW    (IMP_GO | IMP_RST | IMP_HMASRDY | IMP_XMEM | IMP_WRTENBL | IMP_IENAB)

/* Wire framing shared with h316_hi.c / the KA10 NCP-mode IMP device */

#define PFLG_FINAL      0000001
#define PFLG_READY      0000002
#define IMP_MAXDATA     16384

extern int32 tmxr_poll;                                 /* calibrated delay */
extern t_stat udp_create (DEVICE *dptr, const char *premote, int32 *plink);
extern t_stat udp_release (DEVICE *dptr, int32 link);
extern t_stat udp_send (DEVICE *dptr, int32 link, uint16 *pdata, uint16 count);
extern int32 udp_receive (DEVICE *dptr, int32 link, uint16 *pdata, uint16 maxbuf);

/* Debug flags: REG traces guest register reads/writes, INT traces interrupt
   requests, PKT traces wire-level UDP send/receive, and INPUT emits the
   versioned observation-only post-store DMA grammar. Same DBG_ idiom as the
   sibling pdp11_dup.c. */

#define DBG_REG 0x0001
#define DBG_INT 0x0002
#define DBG_PKT 0x0004
#define DBG_INPUT 0x0008

static DEBTAB imp_debug[] = {
    { "REG", DBG_REG, "register reads/writes" },
    { "INT", DBG_INT, "interrupt requests" },
    { "PKT", DBG_PKT, "UDP packet send/receive" },
    { "INPUT", DBG_INPUT, "versioned input DMA evidence" },
    { NULL, 0 }
    };

int32 imp_owc = 0, imp_spo = 0, imp_ostat = 0, imp_omaint = 0;
int32 imp_iwc = 0, imp_spi = 0, imp_istat = 0, imp_imaint = 0;
int32 imp_link = -1;                                    /* UDP link handle, -1 = unattached */
t_bool imp_input_pending = FALSE;                       /* istat GO|WRTENBL asserted, awaiting a datagram */

static uint16 imp_iobuf[IMP_MAXDATA];
static uint16 imp_input_frame[1 + (IMP_MAXDATA / 2)];
static int32 imp_input_frame_words = 0;                 /* retained data words, excluding flags */
static int32 imp_input_frame_next = 0;                  /* next retained data word */
static t_bool imp_input_frame_final = FALSE;
static t_bool imp_input_message_active = FALSE;         /* distinguishes an empty EOM from a READY keepalive */
static uint32 imp_input_addr = 0;                       /* current 18-bit DMA address */
static uint32 imp_input_trace_message = 0;              /* observation-only complete-message identity */
static uint32 imp_input_trace_word = 0;                 /* observation-only word identity within a message */

t_stat imp_rd (int32 *data, int32 PA, int32 access);
t_stat imp_wr (int32 data, int32 PA, int32 access);
t_stat imp_svc_out (UNIT *uptr);
t_stat imp_svc_poll (UNIT *uptr);
t_stat imp_reset (DEVICE *dptr);
t_stat imp_attach (UNIT *uptr, CONST char *cptr);
t_stat imp_detach (UNIT *uptr);
static void imp_start_output (void);
static void imp_check_input (void);
static void imp_clear_input (void);
static void imp_complete_input (t_bool endmsg);
static int32 imp_iack_rx (void);
static int32 imp_iack_tx (void);

/* The serial IMP side presents the high byte of each 16-bit word first,
   whereas PDP-11 memory stores the low byte first.  The conversion is its
   own inverse, so use one helper at both DMA boundaries rather than letting
   input and output drift into independent byte-order rules. */
static uint16 imp_pdp11_wire_word (uint16 word)
{
return (uint16) ((word << 8) | (word >> 8));
}

#define UNIT_V_OUT      0                               /* unit 0: output DMA/completion */
#define UNIT_V_POLL     1                               /* unit 1: input poller */

UNIT imp_unit[2] = {
    { UDATA (&imp_svc_out,  UNIT_ATTABLE, 0) },
    { UDATA (&imp_svc_poll, UNIT_DIS,     0) },
    };

REG imp_reg[] = {
    { ORDATAD (OWC,    imp_owc,    16, "output word count") },
    { ORDATAD (SPO,    imp_spo,    16, "output start address") },
    { ORDATAD (OSTAT,  imp_ostat,  16, "output status") },
    { ORDATAD (OMAINT, imp_omaint, 16, "output maintenance") },
    { ORDATAD (IWC,    imp_iwc,    16, "input word count") },
    { ORDATAD (SPI,    imp_spi,    16, "input start address") },
    { ORDATAD (ISTAT,  imp_istat,  16, "input status") },
    { ORDATAD (IMAINT, imp_imaint, 16, "input maintenance") },
    { NULL }
    };

/* The real IMP11-A's two vectors, 0124 and 0274, are not the standard
   DEC "vec, vec+4" pair that the generic multi-vector DIB assignment
   loop assumes.  Fixed interrupt-ack callbacks survive every generic
   Unibus-table rebuild without pretending the vectors are arithmetic. */

DIB imp_dib = {
    IMP_CSRBASE, IMP_IOLN, &imp_rd, &imp_wr,
    2, IVCL (IMPRX), 0, { &imp_iack_rx, &imp_iack_tx }, IMP_IOLN
    };

DEVICE imp_dev = {
    "IMP", imp_unit, imp_reg, NULL,
    2, 8, 16, 1, 8, 16,
    NULL, NULL, &imp_reset,
    NULL, &imp_attach, &imp_detach,
    &imp_dib, DEV_DIS | DEV_DISABLE | DEV_UBUS | DEV_DEBUG,
    0, imp_debug, NULL, NULL, NULL, NULL, NULL
    };

/* Register read */

static const char *imp_regname (int32 pa)
{
switch (pa & (IMP_IOLN - 1)) {
    case IMP_OWC_OFF:    return "OWC";
    case IMP_SPO_OFF:    return "SPO";
    case IMP_OSTAT_OFF:  return "OSTAT";
    case IMP_OMAINT_OFF: return "OMAINT";
    case IMP_IWC_OFF:    return "IWC";
    case IMP_SPI_OFF:    return "SPI";
    case IMP_ISTAT_OFF:  return "ISTAT";
    case IMP_IMAINT_OFF: return "IMAINT";
    default:             return "(unused)";
    }
}

t_stat imp_rd (int32 *data, int32 PA, int32 access)
{
switch (PA & (IMP_IOLN - 1)) {

    case IMP_OWC_OFF:
        *data = imp_owc;
        break;

    case IMP_SPO_OFF:
        *data = imp_spo;
        break;

    case IMP_OSTAT_OFF:
        *data = imp_ostat;
        break;

    case IMP_OMAINT_OFF:
        *data = imp_omaint;
        break;

    case IMP_IWC_OFF:
        *data = imp_iwc;
        break;

    case IMP_SPI_OFF:
        *data = imp_spi;
        break;

    case IMP_ISTAT_OFF:
        *data = imp_istat;                              /* MASRDY reflects a received READY, not attachment */
        break;

    case IMP_IMAINT_OFF:
        *data = imp_imaint;
        break;

    default:
        *data = 0;                                      /* idummy gap: not decoded */
        break;
    }
sim_debug (DBG_REG, &imp_dev, "read %s -> %06o\n", imp_regname (PA), *data & 0177777);
return SCPE_OK;
}

/* Register write */

t_stat imp_wr (int32 data, int32 PA, int32 access)
{
sim_debug (DBG_REG, &imp_dev, "write %s <- %06o\n", imp_regname (PA), data & 0177777);
switch (PA & (IMP_IOLN - 1)) {

    case IMP_OWC_OFF:
        imp_owc = data & 0177777;
        break;

    case IMP_SPO_OFF:
        imp_spo = data & 0177777;
        break;

    case IMP_OSTAT_OFF:
        if (data & IMP_RST) {
            sim_debug (DBG_REG, &imp_dev, "output half reset\n");
            imp_ostat = 0;
            imp_owc = imp_spo = imp_omaint = 0;
            sim_cancel (&imp_unit[UNIT_V_OUT]);
            break;
            }
        imp_ostat = (imp_ostat & ~IMP_OSTAT_RW) | (data & IMP_OSTAT_RW);
        if (data & IMP_GO)
            imp_start_output ();
        break;

    case IMP_OMAINT_OFF:
        imp_omaint = data & 0177777;
        break;

    case IMP_IWC_OFF:
        imp_iwc = data & 0177777;
        break;

    case IMP_SPI_OFF:
        imp_spi = data & 0177777;
        break;

    case IMP_ISTAT_OFF:
        if (data & IMP_RST) {
            sim_debug (DBG_REG, &imp_dev, "input half reset\n");
            imp_istat = 0;
            imp_iwc = imp_spi = imp_imaint = 0;
            imp_clear_input ();
            break;
            }
        imp_istat = (imp_istat & ~IMP_ISTAT_RW) | (data & IMP_ISTAT_RW);
        if (data & IMP_HMASRDY) {                       /* pulse: tell the peer we're up */
            uint16 flag = PFLG_FINAL | PFLG_READY;
            sim_debug (DBG_PKT, &imp_dev, "HMASRDY pulse%s\n", imp_link >= 0 ? ", sending READY keepalive" : " (unattached, dropped)");
            if (imp_link >= 0)
                udp_send (&imp_dev, imp_link, &flag, 1);
            }
        if ((data & (IMP_GO | IMP_WRTENBL)) == (IMP_GO | IMP_WRTENBL)) {
            sim_debug (DBG_REG, &imp_dev, "input GO|WRTENBL: SPI=%06o IWC=%06o (%d words requested)\n",
                       imp_spi, imp_iwc & 0177777, (0200000 - (imp_iwc & 0177777)) & 0177777);
            if (!imp_input_pending) {
                imp_istat &= ~IMP_ENDMSG;
                imp_input_addr = ((uint32) (imp_istat & IMP_XMEM) << 12) | (uint32) imp_spi;
                imp_input_pending = TRUE;
                CLR_INT (IMPRX);
                }
            if (!sim_is_active (&imp_unit[UNIT_V_POLL]))
                sim_activate (&imp_unit[UNIT_V_POLL], tmxr_poll);
            imp_check_input ();                         /* a datagram may already be queued */
            }
        break;

    case IMP_IMAINT_OFF:
        imp_imaint = data & 0177777;
        break;

    default:
        break;                                          /* idummy gap: not decoded */
    }
return SCPE_OK;
}

/* Begin an output DMA: read the guest's buffer and hand it to the wire */

static void imp_start_output (void)
{
uint32 addr;
int32 nwords;
int32 nbytes;
uint16 flag;

addr = ((uint32) (imp_ostat & IMP_XMEM) << 12) | (uint32) imp_spo;
nwords = (0200000 - (imp_owc & 0177777)) & 0177777;      /* two's-complement word count */
nbytes = nwords << 1;
if (nbytes > (int32) sizeof (imp_iobuf))
    nbytes = (int32) sizeof (imp_iobuf);

if (nbytes > 0)
    Map_ReadW (addr, nbytes, imp_iobuf);

flag = (imp_ostat & IMP_OENDMSG) ? PFLG_FINAL : 0;
if (imp_link >= 0)
    flag |= PFLG_READY;

sim_debug (DBG_PKT, &imp_dev, "output: addr=%o nwords=%d flags=%o%s%s\n", addr, nwords, flag,
           (flag & PFLG_FINAL) ? " FINAL" : "", imp_link < 0 ? " (unattached, dropped)" : "");

if (imp_link >= 0) {
    uint16 frame[1 + (IMP_MAXDATA / 2)];
    int32 i;
    frame[0] = flag;
    for (i = 0; i < (nbytes + 1) / 2; i++)
        /* The IMP11-A shifts the high bit of each DMA word first.  Network
           UNIX builds leaders as consecutive PDP-11 bytes, so convert the
           PDP-11's little-endian memory word to the IMP wire word here. */
        frame[i + 1] = imp_pdp11_wire_word (imp_iobuf[i]);
    udp_send (&imp_dev, imp_link, frame, (uint16) (1 + (nbytes + 1) / 2));
    }

sim_activate (&imp_unit[UNIT_V_OUT], 100);              /* completion latency */
}

/* Output completion: raise OSTAT DONE and the output interrupt */

t_stat imp_svc_out (UNIT *uptr)
{
imp_ostat = (imp_ostat & ~IMP_GO) | IMP_DONE;
if (imp_ostat & IMP_IENAB) {
    sim_debug (DBG_INT, &imp_dev, "output interrupt (vec %04o)\n", imp_iack_tx ());
    SET_INT (IMPTX);
    }
return SCPE_OK;
}

/* Poll for an inbound datagram; deliver it if a read is pending */

static void imp_clear_input (void)
{
imp_input_pending = FALSE;
imp_input_frame_words = imp_input_frame_next = 0;
imp_input_frame_final = FALSE;
imp_input_message_active = FALSE;
imp_input_addr = 0;
sim_cancel (&imp_unit[UNIT_V_POLL]);
CLR_INT (IMPRX);
}

static void imp_complete_input (t_bool endmsg)
{
imp_istat &= ~(IMP_GO | IMP_WRTENBL | IMP_ENDMSG);
if (endmsg)
    imp_istat |= IMP_ENDMSG;
imp_input_pending = FALSE;

if (imp_istat & IMP_IENAB) {
    sim_debug (DBG_INT, &imp_dev, "input interrupt (vec %04o, IWC=%06o%s)\n",
               imp_iack_rx (), imp_iwc & 0177777,
               endmsg ? ", ENDMSG" : "");
    SET_INT (IMPRX);
    }
}

static void imp_check_input (void)
{
int32 count;
int32 maxwords;
int32 available;
int32 nwords;
int32 nbytes;
int32 i;
uint16 flags;
t_bool exhausted;
t_bool final;

if (!imp_input_pending || imp_link < 0)
    return;

while (imp_input_pending) {
    if (imp_input_frame_next >= imp_input_frame_words) {
        count = udp_receive (&imp_dev, imp_link, imp_input_frame,
                             (uint16) (1 + (IMP_MAXDATA / 2)));
        if (count <= 0)
            return;

        flags = imp_input_frame[0];
        sim_debug (DBG_PKT, &imp_dev, "input: received %d word(s), flags=%o%s%s\n",
                   count - 1, flags, (flags & PFLG_READY) ? " READY" : "",
                   (flags & PFLG_FINAL) ? " FINAL" : "");

        if (flags & PFLG_READY)
            imp_istat |= IMP_MASRDY;
        else
            imp_istat &= ~IMP_MASRDY;

        imp_input_frame_words = count - 1;
        imp_input_frame_next = 0;
        imp_input_frame_final = (flags & PFLG_FINAL) != 0;

        if (imp_input_frame_words == 0) {
            final = imp_input_frame_final;
            imp_input_frame_final = FALSE;
            if (final && imp_input_message_active) {
                sim_debug (DBG_INPUT, &imp_dev,
                    "IMP INPUT-COMPLETE version=1 message=%u words=%u\n",
                    (unsigned int) imp_input_trace_message,
                    (unsigned int) imp_input_trace_word);
                imp_input_message_active = FALSE;
                imp_complete_input (TRUE);
                }
            continue;                                   /* idle flag-only READY packets are keepalives */
            }
        if (!imp_input_message_active) {
            imp_input_trace_message++;
            imp_input_trace_word = 0;
            sim_debug (DBG_INPUT, &imp_dev,
                "IMP INPUT-MESSAGE version=1 message=%u\n",
                (unsigned int) imp_input_trace_message);
            }
        imp_input_message_active = TRUE;
        }

    maxwords = (0200000 - (imp_iwc & 0177777)) & 0177777;
    if (maxwords == 0)
        maxwords = 0200000;                             /* IWC zero denotes a full 64K-word DMA span */
    available = imp_input_frame_words - imp_input_frame_next;
    nwords = available < maxwords ? available : maxwords;
    nbytes = nwords * 2;

    for (i = 0; i < nwords; i++)
        /* Input DMA must present the same byte stream the guest driver built
           and parses.  A frame may span several guest buffers, so conversion
           advances from the retained wire-word offset. */
        imp_iobuf[i] = imp_pdp11_wire_word (
            imp_input_frame[1 + imp_input_frame_next + i]);

    Map_WriteW (imp_input_addr, nbytes, imp_iobuf);
    for (i = 0; i < nwords; i++)
        sim_debug (DBG_INPUT, &imp_dev,
            "IMP INPUT-DMA version=1 message=%u word=%u address=%06o wire=%06o guest=%06o\n",
            (unsigned int) imp_input_trace_message,
            (unsigned int) imp_input_trace_word++,
            (unsigned int) ((imp_input_addr + (i * 2)) & 0777777),
            (unsigned int) imp_input_frame[1 + imp_input_frame_next + i],
            (unsigned int) imp_iobuf[i]);
    sim_debug (DBG_PKT, &imp_dev,
        "input DMA: wire first=%06o guest=%06o addr=%o bytes=%d\n",
        imp_input_frame[1 + imp_input_frame_next], imp_iobuf[0],
        imp_input_addr, nbytes);

    imp_input_frame_next += nwords;
    imp_input_addr = (imp_input_addr + nbytes) & 0777777;
    imp_iwc = (imp_iwc + nwords) & 0177777;              /* hardware leaves the residual count */

    exhausted = imp_input_frame_next >= imp_input_frame_words;
    final = exhausted && imp_input_frame_final;
    if (exhausted) {
        imp_input_frame_words = imp_input_frame_next = 0;
        imp_input_frame_final = FALSE;
        }

    if (final) {
        sim_debug (DBG_INPUT, &imp_dev,
            "IMP INPUT-COMPLETE version=1 message=%u words=%u\n",
            (unsigned int) imp_input_trace_message,
            (unsigned int) imp_input_trace_word);
        imp_input_message_active = FALSE;
        imp_complete_input (TRUE);
        return;
        }
    if (imp_iwc == 0) {
        imp_complete_input (FALSE);                     /* buffer full; retain any surplus frame words */
        return;
        }
    }
}

t_stat imp_svc_poll (UNIT *uptr)
{
imp_check_input ();
if (imp_input_pending)
    sim_activate (uptr, tmxr_poll);
return SCPE_OK;
}

static int32 imp_iack_rx (void)
{
return 0274;
}

static int32 imp_iack_tx (void)
{
return 0124;
}

t_stat imp_reset (DEVICE *dptr)
{
imp_owc = imp_spo = imp_ostat = imp_omaint = 0;
imp_iwc = imp_spi = imp_istat = imp_imaint = 0;
imp_clear_input ();
sim_cancel (&imp_unit[UNIT_V_OUT]);
CLR_INT (IMPTX);
return SCPE_OK;
}

t_stat imp_attach (UNIT *uptr, CONST char *cptr)
{
t_stat r;

r = udp_create (&imp_dev, cptr, &imp_link);
if (r != SCPE_OK)
    return r;
imp_clear_input ();
imp_istat &= ~(IMP_GO | IMP_WRTENBL | IMP_MASRDY | IMP_ENDMSG);
uptr->flags |= UNIT_ATT;
uptr->filename = (char *) malloc (strlen (cptr) + 1);
if (uptr->filename != NULL)
    strcpy (uptr->filename, cptr);
return SCPE_OK;
}

t_stat imp_detach (UNIT *uptr)
{
if (imp_link >= 0)
    udp_release (&imp_dev, imp_link);
imp_link = -1;
imp_clear_input ();
imp_istat &= ~(IMP_GO | IMP_WRTENBL | IMP_MASRDY | IMP_ENDMSG);
return detach_unit (uptr);
}
