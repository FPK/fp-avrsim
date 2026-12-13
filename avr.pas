{
   Pretty much a direct port of avrsim by Michel Pollet
   
   -- Original header
   sim_core.c

	Copyright 2008, 2009 Michel Pollet <buserror@gmail.com>

 	This file is part of simavr.

	simavr is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	simavr is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with simavr.  If not, see <http://www.gnu.org/licenses/>.
   --/ Original header
   
   Ported to Object Pascal by Jeppe Johansen - jeppe@j-software.dk
}

{ $define TRACE_ALL}
{ $define TRACE_CALLS}

unit avr;

{$mode objfpc}{$H+}

interface

uses
  sysutils, avrperipheral;

type
   TFlashAddr = dword;

   TAvrState = (cpu_Sleeping, cpu_StepDone);

   TSregField = (S_C, S_Z, S_N, S_V, S_S, S_H, S_T, S_I);

   TDataBreak = record
     startAddress: longword;
     range: longword;
     watchType: byte;  // avoid pulling in gdbserver
   end;
   TDataBreakArray = array of TDataBreak;
   PDataBreakArray = ^TDataBreakArray;

   { TAvr }

   TAvr = class
   private
    fData: array of byte;
    fFLASH: array of byte;
    // Lookup list to indicate which peripheral should manage access
    fIORegisterToPeripheralReference: array of TBasePeripheral;
    fPC: TFlashAddr;
    fCycles: QWord;
    fPCMask : TFlashAddr;
    fSREG: array[TSregField] of boolean;
    fState: TAvrState;

    //fPeripheral: TBasePeripheral;

    // Lists of memory access watch addresses
    fReadDataWatchpoints: TDataBreakArray;
    fWriteDataWatchpoints: TDataBreakArray;

    fDataWatchBreak: boolean;
    fDataWatchAddress: longword;
    fDataWatchType: byte;
    fPausedAtBreak: boolean;
    fDebuggerAttached: boolean;

    fRAMPZ, fEIND: word;

    fExitRequested: boolean;
    fExitCode: byte;

    StopOnJmpCallToZero : boolean;
    fSRamStart: word;
    fIoStart: word;

    fEEPROM: TBasePeripheral;
    fIrqQueue: array of boolean;
    fPendingIrq: boolean;

    function GetAVR6 : boolean;
    function GetData(AIndex: longint): byte;
    function GetFlash(AIndex: longint): byte;
    function GetSREG: byte;
    procedure SetAVR6(AValue : boolean);
    procedure SetIoStart(AValue: word);
    procedure UpdateExtendedRegAddresses;
    procedure SetData(AIndex: longint; AValue: byte);
    procedure SetFlash(AIndex: longint; AValue: byte);

    function Is32bitInstr(apc: TFlashAddr): boolean;
    procedure SetSREG(AValue: byte);

    procedure WriteSREG(r: byte);
    procedure ReadSREG(var r: byte);

    procedure avr_core_watch_write(r: word; v: byte);
    function avr_core_watch_read(r: word): byte;

    function GetIO(r: word; var v: byte): boolean;
    function SetIO(r, v: byte): boolean;
    procedure SetReg(r, v: byte);inline;
    procedure SetGPR(r, v: byte);inline;

    function GetRAM(addr: word): byte;
    procedure SetRAM(addr: word; v: byte);
    procedure SetSP(sp: word);
    function GetSP: word;

    procedure Push8(v: byte);
    function Pop8: byte;
    procedure Push16(v: word);
    function Pop16(): word;
    procedure Push24(v: dword);
    function Pop24(): dword;

    procedure get_r_d_10(o: word; out r, d, vd, vr: byte);inline;
    procedure get_r_dd_10(o: word; out r, d, vr: byte);inline;
    procedure get_k_r16(o: word; out r, k: byte);inline;

    function InterruptPending: boolean;

    function RunOne: TFlashAddr;

    function getRamSize: dword;
    function getFlashSize: dword;
    function getEEPROMSize: word;
    procedure processInterrupts(var newPC: longword);
   protected
    procedure InvalidOpcode; virtual;
    procedure WatchdogReset; virtual;
    procedure SPM; virtual;
   public
    procedure Step(Count: longint);

    procedure WriteFlash(const Data; Count, Offset: longint);
    procedure writeEEPROM(const Data: byte; const Address: word);
    function readEEPROM(const Address: word): byte;
    procedure LoadFlashBinary(const AFilename: string);

    procedure addDataWatch(AAddr, ARange: longword; readBreak: boolean; watchType: byte);
    procedure removeDataWatch(AAddr, ARange: longword; readBreak: boolean; watchType: byte);
    procedure clearDataWatchBreak;
    procedure clearBreakFlag;

    constructor Create(AFlashSize: longint = 256*1024; ARamSize: longint = (32*1024 + 256); AEEPROMSize: word = 1024;
      AVR6 : Boolean = false);

    destructor Destroy; override;

    // Call to set an interrupt request flag
    procedure queueInterrupt(const IrqIndex: byte);
    // Call to clear an interrupt request flag
    // E.g. when writing 1 to a a peripheral's interrupt flag bit
    procedure clearInterrupt(const IrqIndex: byte);

    property RAM[AIndex: longint]: byte read GetData write SetData;
    property Flash[AIndex: longint]: byte read GetFLASH write SetFLASH;

    property SREG: byte read GetSREG write SetSREG;
    property StackPointer: word read GetSP write SetSP;

    property PC: TFlashAddr read fPC write fPC;
    property ClockTicks: qword read fCycles;

    property DoExit: boolean read fExitRequested;
    property ExitCode: byte read fExitCode;
    property AVR6: boolean read GetAVR6 write SetAVR6;
    property flashSize: dword read getFlashSize;
    property ramSize: dword read getRamSize;
    property ramStart: word read fSRamStart write fSRamStart;
    property ioStart: word read fIoStart write SetIoStart;
    property EEPROMsize: word read getEEPROMSize;
    property DataWatchBreak: boolean read fDataWatchBreak;
    property DataWatchAddress: longword read fDataWatchAddress;
    property DataWatchType: byte read fDataWatchType;
    property PausedAtBreak: boolean read fPausedAtBreak;
    property DebuggerAttached: boolean read fDebuggerAttached write fDebuggerAttached;
   end;

const
   R_XL = $1A;
   R_XH = $1B;
   R_YL = $1C;
   R_YH = $1D;
   R_ZL = $1E;
   R_ZH = $1F;

   // The I/O offset does not apply to avrxmega3 or avrtiny
   R_RAMPZ = $3B;
   R_EIND = $3C;
   R_SPL  = $3D;
   R_SPH  = $3E;
   R_SREG = $3F;

implementation

uses
  eeprom_periph;

function TAvr.Is32bitInstr(apc: TFlashAddr): boolean;
var
   o: word;
begin
   o := (fFLASH[apc] or (fFLASH[apc + 1] shl 8)) and $fe0f;
   Result := (o = $9200) or // STS ! Store Direct to fData Space
      (o = $9000) or // LDS Load Direct from fData Space
      (o = $940c) or // JMP Long Jump
      (o = $940d) or // JMP Long Jump
      (o = $940e) or  // CALL Long Call to sub
      (o = $940f); // CALL Long Call to sub
end;

procedure TAvr.SetSREG(AValue: byte);
begin
   WriteSREG(AValue);
end;

function TAvr.GetFlash(AIndex: longint): byte;
begin
   result := fFLASH[AIndex];
end;

function TAvr.GetSREG: byte;
begin
   result:=0;
   ReadSREG(result);
end;

procedure TAvr.SetAVR6(AValue : boolean);
begin
  if AValue then
    fPCMask:=$3fffff
  else
    fPCMask:=$ffff;
  UpdateExtendedRegAddresses;
end;

procedure TAvr.SetIoStart(AValue: word);
begin
  fIoStart := AValue;
  UpdateExtendedRegAddresses;
end;

procedure TAvr.UpdateExtendedRegAddresses;
begin
  // Data addresses of RAMPZ and EIND, 0 if the device has none.
  // Flash is larger than 64 KiB, so ELPM (RAMPZ) is always available;
  // EIND only exists with a 22 bit PC.
  fRAMPZ := R_RAMPZ + fIoStart;
  if GetAVR6 then
    fEIND := R_EIND + fIoStart
  else
    fEIND := 0;
end;

procedure TAvr.SetFlash(AIndex: longint; AValue: byte);
begin
   fFLASH[AIndex] := AValue;
end;

function TAvr.GetData(AIndex: longint): byte;
begin
  if AIndex < length(fData) then
    Result := fData[AIndex]
  else
    Result := 0;
end;

function TAvr.GetAVR6 : boolean;
begin
  Result:=fPCMask=$3fffff;
end;

procedure TAvr.SetData(AIndex: longint; AValue: byte);
begin
   fData[AIndex] := AValue;
end;

procedure TAvr.WriteSREG(r: byte);
var
   i: TSregField;
begin
   for i := low(TSregField) to high(TSregField) do
      fSREG[i] := odd(r shr Ord(i));
end;

procedure TAvr.ReadSREG(var r: byte);
var
   i: TSregField;
begin
   r := 0;
   for i := low(i) to high(i) do
      if fSREG[i] then
         r := r or (1 shl Ord(i));
end;

procedure TAvr.avr_core_watch_write(r: word; v: byte);
var
  i: integer;
begin
   fData[r] := v;

   if length(fWriteDataWatchpoints) > 0 then
   begin
     i := 0;
     while (i < length(fWriteDataWatchpoints)) and
           ((r < fWriteDataWatchpoints[i].startAddress) or
            (r >= (fWriteDataWatchpoints[i].startAddress + fWriteDataWatchpoints[i].range))) do
       inc(i);

     if i < length(fWriteDataWatchpoints) then
     begin
       fDataWatchBreak := true;
       fDataWatchAddress := r;
       fDataWatchType := fWriteDataWatchpoints[i].watchType;
     end;
   end;
end;

function TAvr.avr_core_watch_read(r: word): byte;
var
  i: integer;
begin
   result := fData[r];

   if length(fReadDataWatchpoints) > 0 then
   begin
     i := 0;
     while (i < length(fReadDataWatchpoints)) and
           ((r < fReadDataWatchpoints[i].startAddress) or
            (r >= (fReadDataWatchpoints[i].startAddress + fReadDataWatchpoints[i].range))) do
       inc(i);

     if i < length(fReadDataWatchpoints) then
     begin
       fDataWatchBreak := true;
       fDataWatchAddress := r;
       fDataWatchType := fReadDataWatchpoints[i].watchType;
     end;
   end;
end;

function TAvr.GetIO(r: word; var v: byte): boolean;
begin
  Result := true;
  if (r < length(fIORegisterToPeripheralReference)) and Assigned(fIORegisterToPeripheralReference[r]) then
    fIORegisterToPeripheralReference[r].readIO(r, v)
  else
  begin
    case r of
      $21: v := fExitCode;               // EXITCODEREG
      $22: if fExitRequested then v := 1 // HALTREQUEST
           else v := 0;
      $23: v := byte(fCycles);           // CYCLECOUNT LSB
      $24: v := byte(fCycles shr 8);     //             .
      $25: v := byte(fCycles shr 16);    //             .
      $26: v := byte(fCycles shr 24);    // CYCLECOUNT MSB
      else
        result := false;
    end;
  end;
end;

function TAvr.SetIO(r, v: byte): boolean;
begin
   result := true;
   case r of
      32: write(char(v));
      33: fExitCode := v;
      34: fExitRequested := ((v and 1) = 1);
      48..51: write(hexstr(v,2));
      52: StopOnJmpCallToZero:=v<>0;
   else
      if (r < length(fIORegisterToPeripheralReference)) and Assigned(fIORegisterToPeripheralReference[r]) then
        fIORegisterToPeripheralReference[r].writeIO(r, v)
      else
        result := false;
   end;
end;

procedure TAvr.SetReg(r, v: byte);inline;
begin
   //REG_TOUCH(r);
   if (r = (R_SREG+fIoStart)) then
   begin
      fData[R_SREG+fIoStart] := v;
      // unsplit the fSREG
      WriteSREG(v);
   end;
   if (r >= IoStart) then
   begin
      if not SetIO(r,v) then
         fData[r] := v;
      // TODO
      {if (fIO[io].w.c) then
         fIO[io].w.c(r, v, fIO[io].w.param);
      else
         fData[r] := v;
      if (fIO[io].irq) then begin
         avr_raise_irq(fIO[io].irq + AVR_IOMEM_IRQ_ALL, v);
         for (int i := 0; i < 8; i++)
            avr_raise_irq(fIO[io].irq + i, (v shr i) and 1);
      end;}
   end
   else
      fData[r] := v;
end;

{
 * Write one of the general purpose registers r0..r31. They are plain
 * storage, so skip the SREG and I/O dispatch done by SetReg.
 }
procedure TAvr.SetGPR(r, v: byte);inline;
begin
   fData[r] := v;
end;

{
 * Stack pointer access
 }
function TAvr.GetSP: word;
begin
   Result := fData[R_SPL+fIoStart] or (fData[R_SPH+fIoStart] shl 8);
end;

procedure TAvr.SetSP(sp: word);
begin
   // SPL/SPH are plain storage: no avrsim special register or peripheral
   // is mapped there, so skip the SetReg/SetIO dispatch (hot path for
   // every push, pop, call and return).
   fData[R_SPL+fIoStart] := byte(sp);
   fData[R_SPH+fIoStart] := byte(sp shr 8);
end;

{
 * Set any address to a value; split between registers and SRAM
 }
procedure TAvr.SetRAM(addr: word; v: byte);
begin
   if (addr < fSRamStart) then
      SetReg(addr, v)
   else
      avr_core_watch_write(addr, v);
end;

{
 * Get a value from SRAM.
 }
function TAvr.GetRAM(addr: word): byte;
var
   r: byte;
begin
   if (addr = R_SREG+fIoStart) then
   begin
      {
       * fSREG is special it's reconstructed when read
       * while the core itself uses the 'shortcut' array
       }
      ReadSREG(fData[R_SREG+fIoStart]);
   end
   else if ((addr >= fIoStart) and (addr < fSRamStart)) then
   begin
      r:=0;
      if GetIO(addr, r) then
         fData[Addr] := r;

      // TODO
      {if (fIO[io].r.c) then
         fData[addr] := fIO[io].r.c(addr, fIO[io].r.param);

      if (fIO[io].irq) then begin
         uint8_t v := fData[addr];
         avr_raise_irq(fIO[io].irq + AVR_IOMEM_IRQ_ALL, v);
         for (int i := 0; i < 8; i++)
            avr_raise_irq(fIO[io].irq + i, (v shr i) and 1);
      end;}
   end;
   Result := avr_core_watch_read(addr);
end;

{
 * Stack push accessors. Push/pop 8 and 16 bits
 }
procedure TAvr.Push8(v: byte);
var
   sp: word;
begin
   sp := GetSP();
   SetRAM(sp, v);
   SetSP(sp - 1);
end;

function TAvr.Pop8: byte;
var
   sp: word;
   res: byte;
begin
   sp := GetSP() + 1;
   res := GetRAM(sp);
   SetSP(sp);
   Result := res;
end;

procedure TAvr.Push16(v: word);
var
   sp: word;
begin
   sp := GetSP();
   SetRAM(sp, byte(v));
   SetRAM(word(sp - 1), byte(v shr 8));
   SetSP(word(sp - 2));
end;

function TAvr.Pop16(): word;
var
   sp: word;
begin
   sp := GetSP();
   Result := GetRAM(word(sp + 1)) shl 8;
   Result := Result or GetRAM(word(sp + 2));
   SetSP(word(sp + 2));
end;

procedure TAvr.Push24(v: dword);
begin
   Push8(v);
   Push8(v shr 8);
   Push8(v shr 16);
end;

function TAvr.Pop24(): dword;
var
   res: dword;
begin
   res := Pop8() shl 16;
   res := res or (Pop8() shl 8);
   res := res or Pop8();
   Result := res;
end;

{
 * Called when an invalid opcode is decoded
 }
procedure TAvr.InvalidOpcode;
begin
{#if CONFIG_SIMAVR_TRACE then
   printf( FONT_RED '*** %06x: %-25s Invalid Opcode SP:=%04x O:=%04x \n' FONT_DEFAULT,
         fPC, trace_data^.codeline[pcshr1]^.symbol, GetSP(), fFLASH[fPC] or (fFLASH[fPC+1]shl8));
#else
   AVR_LOG(LOG_ERROR, FONT_RED 'CORE: *** %06x: Invalid Opcode SP:=%04x O:=%04x \n' FONT_DEFAULT,
         fPC, GetSP(), fFLASH[fPC] or (fFLASH[fPC+1]shl8));
#endif then}
end;

procedure TAvr.get_r_d_10(o: word; out r, d, vd, vr: byte);
begin
   r := ((o shr 5) and $10) or (o and $f);
   d := (o shr 4) and $1f;
   vd := fData[d];
   vr := fData[r];
end;

procedure TAvr.get_r_dd_10(o: word; out r, d, vr: byte);inline;
begin
   r := ((o shr 5) and $10) or (o and $f);
   d := (o shr 4) and $1f;
   vr := fData[r];
end;

procedure TAvr.get_k_r16(o: word; out r, k: byte);
begin
   r := 16 + ((o shr 4) and $f);
   k := byte((o and $0f00) shr 4) or (o and $f);
end;

function TAvr.InterruptPending: boolean;
begin
   result := false;
end;

{***************************************************************************\
 *
 * Helper functions for calculating the status register bit values.
 * See the Atmel data sheet for the instruction set for more info.
 *
\***************************************************************************}

function get_add_carry(res, rd, rr: byte; b: integer): boolean;
var
   resb, rdb, rrb: boolean;
begin
   resb := odd(res shr b);
   rdb := odd(rd shr b);
   rrb := odd(rr shr b);
   Result := (rdb and rrb) or (rrb and (not resb)) or ((not resb) and rdb);
end;

function get_add_overflow(res, rd, rr: byte): boolean;
var
   res7, rd7, rr7: boolean;
begin
   res7 := odd(res shr 7);
   rd7 := odd(rd shr 7);
   rr7 := odd(rr shr 7);
   Result := (rd7 and rr7 and (not res7)) or ((not rd7) and (not rr7) and res7);
end;

function get_sub_carry(res, rd, rr: byte; b: integer): boolean;
var
   resb, rdb, rrb: boolean;
begin
   resb := odd(res shr b);
   rdb := odd(rd shr b);
   rrb := odd(rr shr b);
   Result := ((not rdb) and rrb) or (rrb and resb) or (resb and (not rdb));
end;

function get_sub_overflow(res, rd, rr: byte): boolean;
var
   res7, rd7, rr7: boolean;
begin
   res7 := odd(res shr 7);
   rd7 := odd(rd shr 7);
   rr7 := odd(rr shr 7);
   Result := (rd7 and (not rr7) and (not res7)) or ((not rd7) and rr7 and res7);
end;

function get_compare_carry(res, rd, rr: byte; b: integer): boolean;
var
   resb, rdb, rrb: boolean;
begin
   resb := odd(res shr b);
   rdb := odd(rd shr b);
   rrb := odd(rr shr b);
   Result := ((not rdb) and rrb) or (rrb and resb) or (resb and (not rdb));
end;

function get_compare_overflow(res, rd, rr: byte): boolean;
var resb,rdb,rrb: boolean;
begin
   resb := odd(res shr 7);
   rdb := odd(rd shr 7);
   rrb := odd(rr shr 7);
    { The atmel data sheet says the second term is not rd7 for CP
     * but that doesn't make any sense. You be the judge. }
   Result := (rdb and (not rrb) and (not resb)) or ((not rdb) and rrb and resb);
end;

function TAvr.RunOne: TFlashAddr;
var
   opcode: longword;
   new_pc: TFlashAddr;
   cycle: longint;
   b, r, d, vd, vr, q, rd, rdl, rdh, io, s: byte;
   res: byte;
   res16: smallint;
   c: integer;
   k: byte;
   x, y, v: word;
   z, res32: longword;
   op, e, p: longint;
   _set: boolean;
   a: TFlashAddr;
   o: smallint;
   branch: boolean;
   skipInterruptCheck: boolean = false;
begin
   opcode := (fFLASH[fPC + 1] shl 8) or fFLASH[fPC];
{$ifdef TRACE_ALL}
   writeln(StdErr,'$'+hexstr(fPC,PopCnt(fPCMask) div 4),': ','$'+hexstr(opcode,4));
{$endif TRACE_ALL}
   new_pc := (fPC + 2) and fPCMask; // future 'default' fPC
   cycle := 1;
   case (opcode and $f000) of
      $0000:
      begin
         case (opcode) of
            $0000:
            begin // NOP
               //fState('nop\n');
            end
            else
            begin
               case (opcode and $fc00) of
                  $0400:
                  begin // CPC compare with carry 0000 01rd dddd rrrr
                     get_r_d_10(opcode, r, d, vd, vr);
                     res := byte(vd - vr - ord(fSREG[S_C]));
                     //fState('cpc %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
                     if (res <> 0) then
                        fSREG[S_Z] := false;
                     fSREG[S_H] := get_compare_carry(res, vd, vr, 3);
                     fSREG[S_V] := get_compare_overflow(res, vd, vr);
                     fSREG[S_N] := odd(res shr 7);
                     fSREG[S_C] := get_compare_carry(res, vd, vr, 7);
                     fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];

                     //writeln('CPC ', vd, ',',vr,'=',res, ' C',fSREG[S_N], ' N',fSREG[S_N], ' V',fSREG[S_V]);
                  end;
                  $0c00:
                  begin // ADD without carry 0000 11 rd dddd rrrr
                     get_r_d_10(opcode, r, d, vd, vr);
                     res := byte(vd + vr);
                     if (r = d) then
                     begin
                        //fState('lsl %s[%02x] := %02x\n', avr_regname(d), vd, res and $ff);
                     end
                     else
                     begin
                        //fState('add %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
                     end;
                     SetGPR(d, res);
                     fSREG[S_Z] := (res = 0);
                     fSREG[S_H] := get_add_carry(res, vd, vr, 3);
                     fSREG[S_V] := get_add_overflow(res, vd, vr);
                     fSREG[S_N] := odd(res shr 7);
                     fSREG[S_C] := get_add_carry(res, vd, vr, 7);
                     fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                  end;
                  $0800:
                  begin // SBC subtract with carry 0000 10rd dddd rrrr
                     get_r_d_10(opcode, r, d, vd, vr);
                     res := byte(vd - vr - ord(fSREG[S_C]));
                     //fState('sbc %s[%02x], %s[%02x] := %02x\n', avr_regname(d), fData[d], avr_regname(r), fData[r], res);
                     SetGPR(d, res);
                     if (res <> 0) then
                        fSREG[S_Z] := false;
                     fSREG[S_H] := get_sub_carry(res, vd, vr, 3);
                     fSREG[S_V] := get_sub_overflow(res, vd, vr);
                     fSREG[S_N] := odd(res shr 7);
                     fSREG[S_C] := get_sub_carry(res, vd, vr, 7);
                     fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                  end;
                  else
                     case (opcode and $ff00) of
                        $0100:
                        begin // MOVW – Copy Register Word 0000 0001 dddd rrrr
                           d := ((opcode shr 4) and $f) shl 1;
                           r := ((opcode) and $f) shl 1;
                           //fState('movw %s:%s, %s:%s[%02x%02x]\n', avr_regname(d), avr_regname(d+1), avr_regname(r), avr_regname(r+1), fData[r+1], fData[r]);
                           SetGPR(d, fData[r]);
                           SetGPR(d + 1, fData[r + 1]);
                        end;
                        $0200:
                        begin // MULS – Multiply Signed 0000 0010 dddd rrrr
                           r := 16 + (opcode and $f);
                           d := 16 + ((opcode shr 4) and $f);
                           res16 := shortint(fData[r]) * shortint(fData[d]);
                           //fState('muls %s[%d], %s[%02x] := %d\n', avr_regname(d), shortint(fData[d]), avr_regname(r), shortint(fData[r]), res);
                           SetGPR(0, res16);
                           SetGPR(1, res16 shr 8);
                           fSREG[S_C] := odd(res16 shr 15);
                           fSREG[S_Z] := (res16 = 0);
                           Inc(cycle);
                        end;
                        $0300:
                        begin // MUL Multiply 0000 0011 fddd frrr
                           r := 16 + (opcode and $7);
                           d := 16 + ((opcode shr 4) and $7);
                           res16 := 0;
                           c := 0;
                           case (opcode and $88) of
                              $00:
                              begin // MULSU – Multiply Signed Unsigned 0000 0011 0ddd 0rrr
                                 res16 := byte(fData[r]) * shortint(fData[d]);
                                 c := (res16 shr 15) and 1;
                              end;
                              $08:
                              begin // FMUL Fractional Multiply Unsigned 0000 0011 0ddd 1rrr
                                 res16 := byte(fData[r]) * byte(fData[d]);
                                 c := (res16 shr 15) and 1;
                                 res16 := res16 shl 1;
                              end;
                              $80:
                              begin // FMULS – Multiply Signed 0000 0011 1ddd 0rrr
                                 res16 := shortint(fData[r]) * shortint(fData[d]);
                                 c := (res16 shr 15) and 1;
                                 res16 := res16 shl 1;
                              end;
                              $88:
                              begin // FMULSU – Multiply Signed Unsigned 0000 0011 1ddd 1rrr
                                 res16 := byte(fData[r]) * shortint(fData[d]);
                                 c := (res16 shr 15) and 1;
                                 res16 := res16 shl 1;
                              end;
                           end;
                           Inc(cycle);
                           //fState('%s %s[%d], %s[%02x] := %d\n', name, avr_regname(d), shortint(fData[d]), avr_regname(r), shortint(fData[r]), res16);
                           SetGPR(0, res16);
                           SetGPR(1, res16 shr 8);
                           fSREG[S_C] := odd(c);
                           fSREG[S_Z] := (res16 = 0);
                        end;
                        else
                           InvalidOpcode();
                     end;
               end;
            end;
         end;
      end;
      $1000:
      begin
         case (opcode and $fc00) of
            $1800:
            begin // SUB without carry 0000 10 rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := byte(vd - vr);
               //fState('sub %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
               SetGPR(d, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_H] := get_sub_carry(res, vd, vr, 3);
               fSREG[S_V] := get_sub_overflow(res, vd, vr);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_C] := get_sub_carry(res, vd, vr, 7);
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
            end;
            $1000:
            begin // CPSE Compare, skip if equal 0000 00 rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := Ord(vd = vr);
               //fState('cpse %s[%02x], %s[%02x]\t; Will%s skip\n', avr_regname(d), fData[d], avr_regname(r), fData[r], res ? '':' not');
               if (res <> 0) then
               begin
                  if (Is32bitInstr(new_pc)) then
                  begin
                     new_pc := (new_pc + 4) and fPCMask;
                     Inc(cycle, 2);
                  end
                  else
                  begin
                     new_pc := (new_pc + 2) and fPCMask;
                     Inc(cycle);
                  end;
               end;
            end;
            $1400:
            begin // CP Compare 0000 01 rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := byte(vd - vr);
               //fState('cp %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_H] := get_compare_carry(res, vd, vr, 3);
               fSREG[S_V] := get_compare_overflow(res, vd, vr);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_C] := get_compare_carry(res, vd, vr, 7);
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];

               //writeln('CP ', vd, ',',vr,'=',res, ' C',fSREG[S_N], ' N',fSREG[S_N], ' V',fSREG[S_V]);
            end;
            $1c00:
            begin // ADD with carry 0001 11 rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := byte(vd + vr + ord(fSREG[S_C]));
               if (r = d) then
               begin
                  //fState('rol %s[%02x] := %02x\n', avr_regname(d), fData[d], res);
               end
               else
               begin
                  //fState('addc %s[%02x], %s[%02x] := %02x\n', avr_regname(d), fData[d], avr_regname(r), fData[r], res);
               end;
               SetGPR(d, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_H] := get_add_carry(res, vd, vr, 3);
               fSREG[S_V] := get_add_overflow(res, vd, vr);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_C] := get_add_carry(res, vd, vr, 7);
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
            end;
            else
               InvalidOpcode();
         end;
      end;
      $2000:
      begin
         case (opcode and $fc00) of
            $2000:
            begin // AND 0010 00rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := vd and vr;
               if (r = d) then
               begin
                  //fState('tst %s[%02x]\n', avr_regname(d), fData[d]);
               end
               else
               begin
                  //fState('and %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
               end;
               SetGPR(d, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_V] := false;
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
            end;
            $2400:
            begin // EOR 0010 01rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := vd xor vr;
               if (r = d) then
               begin
                  //fState('clr %s[%02x]\n', avr_regname(d), fData[d]);
               end
               else
               begin
                  //fState('eor %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
               end;
               SetGPR(d, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_V] := false;
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
            end;
            $2800:
            begin // OR Logical OR 0010 10rd dddd rrrr
               get_r_d_10(opcode, r, d, vd, vr);
               res := vd or vr;
               //fState('or %s[%02x], %s[%02x] := %02x\n', avr_regname(d), vd, avr_regname(r), vr, res);
               SetGPR(d, res);
               fSREG[S_Z] := (res = 0);
               fSREG[S_N] := odd(res shr 7);
               fSREG[S_V] := false;
               fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
            end;
            $2c00:
            begin // MOV 0010 11rd dddd rrrr
               get_r_dd_10(opcode, r, d, vr);
               res := vr;
               //fState('mov %s, %s[%02x] := %02x\n', avr_regname(d), avr_regname(r), vr, res);
               SetGPR(d, res);
            end;
            else
               InvalidOpcode();
         end;
      end;
      $3000:
      begin // CPI 0011 KKKK rrrr KKKK
         get_k_r16(opcode, r, k);
         vr := fData[r];
         res := byte(vr - k);
         //fState('cpi %s[%02x], $%02x\n', avr_regname(r), vr, k);
         fSREG[S_Z] := (res = 0);
         fSREG[S_H] := get_compare_carry(res, vr, k, 3);
         fSREG[S_V] := get_compare_overflow(res, vr, k);
         fSREG[S_N] := odd(res shr 7);
         fSREG[S_C] := get_compare_carry(res, vr, k, 7);
         fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
      end;
      $4000:
      begin // SBCI Subtract Immediate With Carry 0101 10 kkkk dddd kkkk
         get_k_r16(opcode, r, k);
         vr := fData[r];
         res := byte(vr - k - ord(fSREG[S_C]));
         //fState('sbci %s[%02x], $%02x := %02x\n', avr_regname(r), fData[r], k, res);
         SetGPR(r, res);
         if (res <> 0) then
            fSREG[S_Z] := false;
         fSREG[S_N] := odd(res shr 7);
         fSREG[S_H] := get_sub_carry(res, vr, k, 3);
         fSREG[S_V] := get_sub_overflow(res, vr, k);
         fSREG[S_C] := ((k + ord(fSREG[S_C])) > vr);
         fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
      end;
      $5000:
      begin // SUB Subtract Immediate 0101 10 kkkk dddd kkkk
         get_k_r16(opcode, r, k);
         vr := fData[r];
         res := byte(vr - k);
         //fState('subi %s[%02x], $%02x := %02x\n', avr_regname(r), fData[r], k, res);
         SetGPR(r, res);
         fSREG[S_Z] := (res = 0);
         fSREG[S_N] := odd(res shr 7);
         fSREG[S_H] := get_sub_carry(res, vr, k, 3);
         fSREG[S_V] := get_sub_overflow(res, vr, k);
         fSREG[S_C] := (k > vr);
         fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
      end;
      $6000:
      begin // ORI aka SBR Logical AND with Immediate 0110 kkkk dddd kkkk
         get_k_r16(opcode, r, k);
         res := fData[r] or k;
         //fState('ori %s[%02x], $%02x\n', avr_regname(r), fData[r], k);
         SetGPR(r, res);
         fSREG[S_Z] := (res = 0);
         fSREG[S_N] := odd(res shr 7);
         fSREG[S_V] := false;
         fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
      end;
      $7000:
      begin // ANDI Logical AND with Immediate 0111 kkkk dddd kkkk
         get_k_r16(opcode, r, k);
         res := fData[r] and k;
         //fState('andi %s[%02x], $%02x\n', avr_regname(r), fData[r], k);
         SetGPR(r, res);
         fSREG[S_Z] := (res = 0);
         fSREG[S_N] := odd(res shr 7);
         fSREG[S_V] := false;
         fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
      end;
      $a000,
      $8000:
      begin
         case (opcode and $d008) of
            $a000,
            $8000:
            begin // LD (LDD) or ST (STD) – Load/Store Indirect using Z 10q0 qq0r rrrr 0qqq
               // This check overlaps with the 16 bit LDS/STS instructions of reduced core tiny
               // Todo: only activate this check if debugging a tiny
               if (ramStart <= $40) and ((opcode and $A000) = $A000) then
               begin
                 r := 16 + ((opcode shr 4) and $0F);
                 q := ((opcode shr 5) and $30) or (opcode and $0F);
                 if (opcode and $0100) = 0  then
                   q := q or $80
                 else
                   q := q or $40;

                 if (opcode and $800) = 0 then // LDS
                   SetGPR(r, GetRAM(q))
                 else                          // STS
                   SetRAM(q, fData[r]);
               end
               else
               begin
                 v := fData[R_ZL] or (fData[R_ZH] shl 8);
                 r := (opcode shr 4) and $1f;
                 q := ((opcode and $2000) shr 8) or ((opcode and $0c00) shr 7) or (opcode and $7);
                 if (opcode and $0200) <> 0 then
                 begin
                    //fState('st (Z+%d[%04x]), %s[%02x]\n', q, v+q, avr_regname(r), fData[r]);
                    SetRAM(v + q, fData[r]);
                 end
                 else
                 begin
                    //fState('ld %s, (Z+%d[%04x]):=[%02x]\n', avr_regname(r), q, v+q, fData[v+q]);
                    SetGPR(r, GetRAM(v + q));
                 end;
                 Inc(cycle); // 2 cycles, 3 for tinyavr
               end
            end;
            $a008,
            $8008:
            begin // LD (LDD) or ST (STD) – Load Indirect using Y 10q0 qq0r rrrr 1qqq
               v := fData[R_YL] or (fData[R_YH] shl 8);
               r := (opcode shr 4) and $1f;
               q := ((opcode and $2000) shr 8) or ((opcode and $0c00) shr 7) or (opcode and $7);
               if (opcode and $0200) <> 0 then
               begin
                  //fState('st (Y+%d[%04x]), %s[%02x]\n', q, v+q, avr_regname(r), fData[r]);
                  SetRAM(v + q, fData[r]);
               end
               else
               begin
                  //fState('ld %s, (Y+%d[%04x]):=[%02x]\n', avr_regname(r), q, v+q, fData[v+q]);
                  SetGPR(r, GetRAM(v + q));
               end;
               cycle := cycle + 1; // 2 cycles, 3 for tinyavr
            end;
            else
               InvalidOpcode();
         end;
      end;
      $9000:
      begin
         { this is an annoying special , but at least these lines handle all the fSREG set/clear opcodes }
         if ((opcode and $ff0f) = $9408) then
         begin
            b := (opcode shr 4) and 7;
            // Execute next instruction before triggering pending interrupts
            if (b = ord(S_I)) and not fSREG[S_I] then
              skipInterruptCheck := true;
            //fState('%s%c\n', opcode and $0080 ? 'cl' : 'se', _sreg_bit_name[b]);
            fSREG[TSregField(b)] := ((opcode and $0080) = 0);
         end
         else
            case (opcode) of
               $9588:
               begin // SLEEP
                  //fState('sleep\n');
               { Don't sleep if there are interrupts about to be serviced. then
               * Without this check, it was possible to incorrectly enter a fState
               * in which the cpu was sleeping and interrupts were disabled. For more
               * details, see the commit message. }
                  if ((not InterruptPending()) or (not fSREG[S_I])) then
                     fState := cpu_Sleeping;
               end;
               $9598:
               begin // BREAK
                  if fDebuggerAttached then
                  begin
                    // PC does not advance
                    new_pc := fPC;
                    cycle := 0;
                    fPausedAtBreak := true;
                  end;
                  // else treat as NOP
               end;
               $95a8:
               begin // WDR
                  //fState('wdr\n');
                  WatchdogReset;
               end;
               $95e8:
               begin // SPM
                  SPM;
               end;
               $95f8:
               begin // SPM Z+
                  SPM;
                  z := fData[R_ZL] or (fData[R_ZH] shl 8);
                  Inc(z);
                  SetGPR(R_ZH, z shr 8);
                  SetGPR(R_ZL, byte(z));
               end;
               $9409, // IJMP Indirect jump 1001 0100 0000 1001
               $9419, // EIJMP Indirect jump 1001 0100 0001 1001 bit 4 is 'indirect'
               $9509, // ICALL Indirect Call to Subroutine 1001 0101 0000 1001
               $9519:
               begin // EICALL Indirect Call to Subroutine 1001 0101 0001 1001 bit 8 is 'push pc'
                  e := opcode and $10;
                  p := opcode and $100;
                  if (e <> 0) and (fEIND = 0) then
                     InvalidOpcode();
                  z := fData[R_ZL] or (fData[R_ZH] shl 8);
                  if (e <> 0) then
                     z := z or (fData[fEIND] shl 16);
                  //fState('%si%s Z[%04x]\n', e?'e':'', p?'call':'jmp', z shl 1);
                  if (p <> 0) then
                  begin
                     Inc(cycle);
                     if fPCMask=$ffff then
                       Push16(new_pc shr 1)
                     else
                       Push24(new_pc shr 1);
                  end;
                  new_pc := (z shl 1) and fPCMask;
                  if (new_pc=0) and StopOnJmpCallToZero then
                    raise Exception.Create('ICALL/IJMP/EIJMP/EICALL to 0');
{$ifdef TRACE_CALLS}
                  writeln(StdErr,'Indirect call/jmp to: $',hexstr(new_pc,PopCnt(fPCMask) div 4));
{$endif TRACE_CALLS}
                  Inc(cycle);
               end;
               $9518, // RETI
               $9508:
               begin // RET
                  if fPCMask=$ffff then
                    new_pc := Pop16() shl 1
                  else
                    new_pc := Pop24() shl 1;
                  if (opcode and $10) <> 0 then // reti
                  begin
                     fSREG[S_I] := true;
                     skipInterruptCheck := true;
                  end;
                  cycle := cycle + 3;
                  //fState('ret%s\n', opcode and $10 ? 'i' : '');
               end;
               $95c8:
               begin // LPM Load Program Memory R0 <- (Z)
                  z := fData[R_ZL] or (fData[R_ZH] shl 8);
                  //fState('lpm %s, (Z[%04x])\n', avr_regname(0), z);
                  cycle := cycle + 2; // 3 cycles
                  SetGPR(0, fFLASH[z]);
               end;
               $9408, $9418, $9428, $9438, $9448, $9458, $9468,
               $9478:
               begin // BSET 1001 0100 0ddd 1000
                  b := (opcode shr 4) and 7;
                  fSREG[TSregField(b)] := true;
                  //fState('bset %c\n', _sreg_bit_name[b]);
               end;
               $9488, $9498, $94a8, $94b8, $94c8, $94d8, $94e8,
               $94f8: // bit 7 is 'clear vs set'
               begin // BCLR 1001 0100 1ddd 1000
                  b := (opcode shr 4) and 7;
                  fSREG[TSregField(b)] := false;
                  //fState('bclr %c\n', _sreg_bit_name[b]);
               end;
               else
               begin
                  case (opcode and $fe0f) of
                     $9000:
                     begin // LDS Load Direct from fData Space, 32 bits
                        r := (opcode shr 4) and $1f;
                        x := (fFLASH[new_pc + 1] shl 8) or fFLASH[new_pc];
                        new_pc := (new_pc + 2) and fPCMask;
                        //fState('lds %s[%02x], $%04x\n', avr_regname(r), fData[r], x);
                        SetGPR(r, GetRAM(x));
                        Inc(cycle); // 2 cycles
                     end;
                     $9005,
                     $9004:
                     begin // LPM Load Program Memory 1001 000d dddd 01oo
                        z := fData[R_ZL] or (fData[R_ZH] shl 8);
                        r := (opcode shr 4) and $1f;
                        op := opcode and 3;
                        //fState('lpm %s, (Z[%04x]%s)\n', avr_regname(r), z, opcode?'+':'');
                        SetGPR(r, fFLASH[z]);
                        if (op = 1) then
                        begin
                           Inc(z);
                           SetGPR(R_ZH, z shr 8);
                           SetGPR(R_ZL, byte(z));
                        end;
                        cycle := cycle + 2; // 3 cycles
                     end;
                     $9006,
                     $9007:
                     begin // ELPM Extended Load Program Memory 1001 000d dddd 01oo
                        if fRAMPZ = 0 then
                           InvalidOpcode();
                        z := fData[R_ZL] or (fData[R_ZH] shl 8) or (fData[fRAMPZ] shl 16);
                        r := (opcode shr 4) and $1f;
                        op := opcode and 3;
                        //fState('elpm %s, (Z[%02x:%04x]%s)\n', avr_regname(r), z shr 16, zand$ffff, opcode?'+':'');
                        SetGPR(r, fFLASH[z]);
                        if (op = 3) then
                        begin
                           Inc(z);
                           SetReg(fRAMPZ, z shr 16);
                           SetGPR(R_ZH, z shr 8);
                           SetGPR(R_ZL, z);
                        end;
                        cycle := cycle + 2; // 3 cycles
                     end;
                  {
                  * Load store instructions
                  *
                  * 1001 00sr rrrr iioo
                  * s := 0 := load, 1 := store
                  * ii := 16 bits register index, 11 := Z, 10 := Y, 00 := X
                  * oo := 1) post increment, 2) pre-decrement
                  }
                     $900c,
                     $900d,
                     $900e:
                     begin // LD Load Indirect from fData using X 1001 000r rrrr 11oo
                        op := opcode and 3;
                        res16 := (opcode shr 4) and $1f;
                        x := (fData[R_XH] shl 8) or fData[R_XL];
                        //fState('ld %s, %sX[%04x]%s\n', avr_regname(res16), op = 2 ? '--' : '', x, op = 1 ? '++' : '');
                        Inc(cycle); // 2 cycles (1 for tinyavr, except with inc/dec 2)
                        if (op = 2) then
                           Dec(x);
                        SetGPR(res16, GetRAM(x));
                        if (op = 1) then
                           Inc(x);
                        SetGPR(R_XH, x shr 8);
                        SetGPR(R_XL, byte(x));
                     end;
                     $920c,
                     $920d,
                     $920e:
                     begin // ST Store Indirect fData Space X 1001 001r rrrr 11oo
                        op := opcode and 3;
                        r := (opcode shr 4) and $1f;
                        x := (fData[R_XH] shl 8) or fData[R_XL];
                        //fState('st %sX[%04x]%s, %s[%02x] \n', op = 2 ? '--' : '', x, op = 1 ? '++' : '', avr_regname(r), fData[r]);
                        Inc(cycle); // 2 cycles, except tinyavr
                        if (op = 2) then
                           Dec(x);
                        SetRAM(x, fData[r]);
                        if (op = 1) then
                           Inc(x);
                        SetGPR(R_XH, x shr 8);
                        SetGPR(R_XL, byte(x));
                     end;
                     $9009,
                     $900a:
                     begin // LD Load Indirect from fData using Y 1001 000r rrrr 10oo
                        op := opcode and 3;
                        r := (opcode shr 4) and $1f;
                        y := (fData[R_YH] shl 8) or fData[R_YL];
                        //fState('ld %s, %sY[%04x]%s\n', avr_regname(r), op = 2 ? '--' : '', y, op = 1 ? '++' : '');
                        Inc(cycle); // 2 cycles, except tinyavr
                        if (op = 2) then
                           Dec(y);
                        SetGPR(r, GetRAM(y));
                        if (op = 1) then
                           Inc(y);
                        SetGPR(R_YH, byte(y shr 8));
                        SetGPR(R_YL, byte(y));
                     end;
                     $9209,
                     $920a:
                     begin // ST Store Indirect fData Space Y 1001 001r rrrr 10oo
                        op := opcode and 3;
                        r := (opcode shr 4) and $1f;
                        y := (fData[R_YH] shl 8) or fData[R_YL];
                        //fState('st %sY[%04x]%s, %s[%02x]\n', op = 2 ? '--' : '', y, op = 1 ? '++' : '', avr_regname(r), fData[r]);
                        Inc(cycle);
                        if (op = 2) then
                           Dec(y);
                        SetRAM(y, fData[r]);
                        if (op = 1) then
                           Inc(y);
                        SetGPR(R_YH, byte(y shr 8));
                        SetGPR(R_YL, byte(y));
                     end;
                     $9200:
                     begin // STS not  Store Direct to fData Space, 32 bits
                        r := (opcode shr 4) and $1f;
                        x := (fFLASH[new_pc + 1] shl 8) or fFLASH[new_pc];
                        new_pc := (new_pc + 2) and fPCMask;
                        //fState('sts $%04x, %s[%02x]\n', x, avr_regname(r), fData[r]);
                        Inc(cycle);
                        SetRAM(x, fData[r]);
                     end;
                     $9001,
                     $9002:
                     begin // LD Load Indirect from fData using Z 1001 001r rrrr 00oo
                        op := opcode and 3;
                        r := (opcode shr 4) and $1f;
                        z := (fData[R_ZH] shl 8) or fData[R_ZL];
                        //fState('ld %s, %sZ[%04x]%s\n', avr_regname(r), op = 2 ? '--' : '', z, op = 1 ? '++' : '');
                        Inc(cycle);
                        ; // 2 cycles, except tinyavr
                        if (op = 2) then
                           Dec(z);
                        SetGPR(r, GetRAM(z));
                        if (op = 1) then
                           Inc(z);
                        SetGPR(R_ZH, byte(z shr 8));
                        SetGPR(R_ZL, byte(z));
                     end;
                     $9201,
                     $9202:
                     begin // ST Store Indirect fData Space Z 1001 001r rrrr 00oo
                        op := opcode and 3;
                        r := (opcode shr 4) and $1f;
                        z := (fData[R_ZH] shl 8) or fData[R_ZL];
                        //fState('st %sZ[%04x]%s, %s[%02x] \n', op = 2 ? '--' : '', z, op = 1 ? '++' : '', avr_regname(r), fData[r]);
                        Inc(cycle); // 2 cycles, except tinyavr
                        if (op = 2) then
                           Dec(z);
                        SetRAM(z, fData[r]);
                        if (op = 1) then
                           Inc(z);
                        SetGPR(R_ZH, z shr 8);
                        SetGPR(R_ZL, byte(z));
                     end;
                     $900f:
                     begin // POP 1001 000d dddd 1111
                        r := (opcode shr 4) and $1f;
                        SetGPR(r, Pop8());
                        //fState('pop %s (@%04x)[%02x]\n', avr_regname(r), sp, fData[sp]);
                        Inc(cycle);
                     end;
                     $920f:
                     begin // PUSH 1001 001d dddd 1111
                        r := (opcode shr 4) and $1f;
                        Push8(fData[r]);
                        //fState('push %s[%02x] (@%04x)\n', avr_regname(r), fData[r], sp);
                        Inc(cycle);
                     end;
                     $9400:
                     begin // COM – One’s Complement
                        r := (opcode shr 4) and $1f;
                        res := $ff - fData[r];
                        //fState('com %s[%02x] := %02x\n', avr_regname(r), fData[r], res);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := false;
                        fSREG[S_C] := true;
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $9401:
                     begin // NEG – Two’s Complement
                        r := (opcode shr 4) and $1f;
                        rd := fData[r];
                        res := byte($00 - rd);
                        //fState('neg %s[%02x] := %02x\n', avr_regname(r), rd, res);
                        SetGPR(r, res);
                        fSREG[S_H] := odd((res shr 3) or (rd shr 3));
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := (res = $80);
                        fSREG[S_C] := (res <> 0);
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $9402:
                     begin // SWAP – Swap Nibbles
                        r := (opcode shr 4) and $1f;
                        res := (fData[r] shr 4) or byte(fData[r] shl 4);
                        //fState('swap %s[%02x] := %02x\n', avr_regname(r), fData[r], res);
                        SetGPR(r, res);
                     end;
                     $9403:
                     begin // INC – Increment
                        r := (opcode shr 4) and $1f;
                        res := byte(fData[r] + 1);
                        //fState('inc %s[%02x] := %02x\n', avr_regname(r), fData[r], res);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := (res = $80);
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $9405:
                     begin // ASR – Arithmetic Shift Right 1001 010d dddd 0101
                        r := (opcode shr 4) and $1f;
                        vr := fData[r];
                        res := (vr shr 1) or (vr and $80);
                        //fState('asr %s[%02x]\n', avr_regname(r), vr);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_C] := odd(vr);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := fSREG[S_N] xor fSREG[S_C];
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $9406:
                     begin // LSR 1001 010d dddd 0110
                        r := (opcode shr 4) and $1f;
                        vr := fData[r];
                        res := vr shr 1;
                        //fState('lsr %s[%02x]\n', avr_regname(r), vr);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_C] := odd(vr);
                        fSREG[S_N] := false;
                        fSREG[S_V] := fSREG[S_N] xor fSREG[S_C];
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $9407:
                     begin // ROR 1001 010d dddd 0111
                        r := (opcode shr 4) and $1f;
                        vr := fData[r];
                        if fSREG[S_C] then
                           res := $80 or vr shr 1
                        else
                           res := vr shr 1;
                        //fState('ror %s[%02x]\n', avr_regname(r), vr);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_C] := odd(vr);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := fSREG[S_N] xor fSREG[S_C];
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $940a:
                     begin // DEC – Decrement
                        r := (opcode shr 4) and $1f;
                        res := byte(fData[r] - 1);
                        //fState('dec %s[%02x] := %02x\n', avr_regname(r), fData[r], res);
                        SetGPR(r, res);
                        fSREG[S_Z] := (res = 0);
                        fSREG[S_N] := (res shr 7)<>0;
                        fSREG[S_V] := (res = $7f);
                        fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                     end;
                     $940c,
                     $940d:
                     begin // JMP Long Call to sub, 32 bits
                        a := ((opcode and $01f0) shr 3) or (opcode and 1);
                        x := (fFLASH[new_pc + 1] shl 8) or fFLASH[new_pc];
                        a := (a shl 16) or x;
                        //fState('jmp $%06x\n', a);
                        new_pc := (a shl 1) and fPCMask;
                        if (new_pc=0) and StopOnJmpCallToZero then
                          raise Exception.Create('JMP to 0');
                        cycle := cycle + 2;
                     end;
                     $940e,
                     $940f:
                     begin // CALL Long Call to sub, 32 bits
                        a := ((opcode and $01f0) shr 3) or (opcode and 1);
                        x := (fFLASH[new_pc + 1] shl 8) or fFLASH[new_pc];
                        a := (a shl 16) or x;
                        //fState('call $%06x\n', a);
                        new_pc := (new_pc + 2) and fPCMask;
                        if fPCMask=$ffff then
                          Push16(new_pc shr 1)
                        else
                          Push24(new_pc shr 1);
                        new_pc := (a shl 1) and fPCMask;
                        if (new_pc=0) and StopOnJmpCallToZero then
                          raise Exception.Create('CALL to 0');
{$ifdef TRACE_CALLS}
                        writeln(StdErr,'CALL $',hexstr(new_pc,PopCnt(fPCMask) div 4));
{$endif TRACE_CALLS}
                        cycle := cycle + 3; // 4 cycles; FIXME 5 on devices with 22 bit fPC
                     end;
                     else
                     begin
                        case (opcode and $ff00) of
                           $9600:
                           begin // ADIW - Add Immediate to Word 1001 0110 KKdd KKKK
                              r := 24 + ((opcode shr 3) and $6);
                              k := ((opcode and $00c0) shr 2) or (opcode and $f);
                              rdl := fData[r];
                              rdh := fData[r + 1];
                              res32 := rdl or (rdh shl 8);
                              //fState('adiw %s:%s[%04x], $%02x\n', avr_regname(r), avr_regname(r+1), res32, k);
                              res32 := res32 + k;
                              SetGPR(r + 1, byte(res32 shr 8));
                              SetGPR(r, byte(res32));
                              fSREG[S_V] := (not odd(rdh shr 7)) and (odd(res32 shr 15));
                              fSREG[S_Z] := ((res32 and $ffff) = 0);
                              fSREG[S_N] := odd(res32 shr 15);
                              fSREG[S_C] := (not (odd(res32 shr 15))) and odd(rdh shr 7);
                              fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                              Inc(cycle);
                           end;
                           $9700:
                           begin // SBIW - Subtract Immediate from Word 1001 0110 KKdd KKKK
                              r := 24 + ((opcode shr 3) and $6);
                              k := ((opcode and $00c0) shr 2) or (opcode and $f);
                              rdl := fData[r];
                              rdh := fData[r + 1];
                              res32 := rdl or (rdh shl 8);
                              //fState('sbiw %s:%s[%04x], $%02x\n', avr_regname(r), avr_regname(r+1), res, k);
                              res32 := longword(integer(res32) - k);
                              SetGPR(r + 1, byte(res32 shr 8));
                              SetGPR(r, byte(res32));
                              fSREG[S_V] := odd(rdh shr 7) and (odd(not (res32 shr 15)));
                              fSREG[S_Z] := ((res32 and $ffff) = 0);
                              fSREG[S_N] := odd(res32 shr 15);
                              fSREG[S_C] := (odd(res32 shr 15)) and odd((not rdh) shr 7);
                              fSREG[S_S] := fSREG[S_N] xor fSREG[S_V];
                              Inc(cycle);
                           end;
                           $9800:
                           begin // CBI - Clear Bit in I/O Register 1001 1000 AAAA Abbb
                              io := ((opcode shr 3) and $1f) + 32;
                              b := opcode and $7;
                              res := GetRAM(io) and (not (1 shl b));
                              //fState('cbi %s[%04x], $%02x := %02x\n', avr_regname(io), fData[io], 1shlb, res);
                              SetRAM(io, res);
                              Inc(cycle);
                           end;
                           $9900:
                           begin // SBIC - Skip if Bit in I/O Register is Cleared 1001 0111 AAAA Abbb
                              io := ((opcode shr 3) and $1f) + 32;
                              b := opcode and $7;
                              res := GetRAM(io) and (1 shl b);
                              //fState('sbic %s[%04x], $%02x\t; Will%s branch\n', avr_regname(io), fData[io], 1shlb, not res?'':' not');
                              if (not (res <> 0)) then
                              begin
                                 if (Is32bitInstr(new_pc)) then
                                 begin
                                    new_pc := (new_pc + 4) and fPCMask;
                                    cycle := cycle + 2;
                                 end
                                 else
                                 begin
                                    new_pc := (new_pc + 2) and fPCMask;
                                    Inc(cycle);
                                 end;
                              end;
                           end;
                           $9a00:
                           begin // SBI - Set Bit in I/O Register 1001 1000 AAAA Abbb
                              io := ((opcode shr 3) and $1f) + 32;
                              b := opcode and $7;
                              res := GetRAM(io) or (1 shl b);
                              //fState('sbi %s[%04x], $%02x := %02x\n', avr_regname(io), fData[io], 1shlb, res);
                              SetRAM(io, res);
                              Inc(cycle);
                           end;
                           $9b00:
                           begin // SBIS - Skip if Bit in I/O Register is Set 1001 1011 AAAA Abbb
                              io := ((opcode shr 3) and $1f) + 32;
                              b := opcode and $7;
                              res := GetRAM(io) and (1 shl b);
                              //fState('sbis %s[%04x], $%02x\t; Will%s branch\n', avr_regname(io), fData[io], 1shlb, res?'':' not');
                              if (res <> 0) then
                              begin
                                 if (Is32bitInstr(new_pc)) then
                                 begin
                                    new_pc := (new_pc + 4) and fPCMask;
                                    cycle := cycle + 2;
                                 end
                                 else
                                 begin
                                    new_pc := (new_pc + 2) and fPCMask;
                                    Inc(cycle);
                                 end;
                              end;
                           end;
                           else
                              case (opcode and $fc00) of
                                 $9c00:
                                 begin // MUL - Multiply Unsigned 1001 11rd dddd rrrr
                                    get_r_d_10(opcode, r, d, vd, vr);
                                    res16 := smallint(vd * vr);
                                    //fState('mul %s[%02x], %s[%02x] := %04x\n', avr_regname(d), vd, avr_regname(r), vr, res);
                                    Inc(cycle);
                                    SetGPR(0, byte(res16));
                                    SetGPR(1, byte(res16 shr 8));
                                    fSREG[S_Z] := (res16 = 0);
                                    fSREG[S_C] := (res16 shr 15)<>0;
                                 end;
                                 else
                                    InvalidOpcode();
                              end;
                        end;
                     end;
                  end;
               end;
            end;
      end;
      $b000:
      begin
         case (opcode and $f800) of
            $b800:
            begin // OUT A,Rr 1011 1AAr rrrr AAAA
               r := (opcode shr 4) and $1f;
               d := (((opcode shr 5) and $30) or (opcode and $f)) + fIoStart;
               //fState('out %s, %s[%02x]\n', avr_regname(A), avr_regname(r), fData[r]);
               SetRAM(d, fData[r]);
            end;
            $b000:
            begin // IN Rd,A 1011 0AAr rrrr AAAA
               r := (opcode shr 4) and $1f;
               d := ((((opcode shr 9) and 3) shl 4) or ((opcode) and $f)) + fIoStart;
               //fState('in %s, %s[%02x]\n', avr_regname(r), avr_regname(A), fData[A]);
               SetGPR(r, GetRAM(d));
            end;
            else
               InvalidOpcode();
         end;
      end;
      $c000:
      begin
         // RJMP 1100 kkkk kkkk kkkk
         // int16_t o := ((int16_t)(opcode shl 4)) shr 4; // CLANG BUGnot
         o := smallint((word(opcode) shl 4) and $ffff) div 16;
         //fState('rjmp .%d [%06x]\n', o, (new_pc + (o shl 1)) and fPCMask);
         new_pc := (new_pc + (o shl 1)) and fPCMask;
         Inc(cycle);
      end;
      $d000:
      begin
         // RCALL 1100 kkkk kkkk kkkk
         // int16_t o := ((int16_t)(opcode shl 4)) shr 4; // CLANG BUGnot
         o := smallint((word(opcode) shl 4) and $ffff) div 16;
         //fState('rcall .%d [%06x]\n', o, (new_pc + (o shl 1)) and fPCMask);
         if fPCMask=$ffff then
           Push16(new_pc shr 1)
         else
           Push24(new_pc shr 1);
         new_pc := (new_pc + (o shl 1)) and fPCMask;
{$ifdef TRACE_CALLS}
         writeln(StdErr,'RCALL $',hexstr(new_pc,PopCnt(fPCMask) div 4));
{$endif TRACE_CALLS}
         cycle := cycle + 2;
         // 'rcall .1' is used as a cheap 'push 16 bits of room on the stack'
      end;
      $e000:
      begin // LDI Rd, K 1110 KKKK RRRR KKKK -- aka SER (LDI r, $ff)
         d := 16 + ((opcode shr 4) and $f);
         k := ((opcode and $0f00) shr 4) or (opcode and $f);
         //fState('ldi %s, $%02x\n', avr_regname(d), k);
         SetGPR(d, k);
      end;
      $f000:
      begin
         case (opcode and $fe00) of
            $f000,
            $f200,
            $f400,
            $f600:
            begin // All the fSREG branches
               o := smallint(smallint(opcode shl 6) shr 9); // offset
               s := opcode and 7;
               _set := (opcode and $0400) = 0; // this bit means BRXC otherwise BRXS
               branch := ((fSREG[TSregField(s)]) and _set) or ((not (fSREG[TSregField(s)])) and (not _set));
               {const char *names[2][8] := begin
                  begin 'brcc', 'brne', 'brpl', 'brvc', NULL, 'brhc', 'brtc', 'brid'end,;
                  begin 'brcs', 'breq', 'brmi', 'brvs', NULL, 'brhs', 'brts', 'brie'end,;
               end;;
               if (names[_set][s]) then begin
                  //fState('%s .%d [%06x]\t; Will%s branch\n', names[_set][s], o, (new_pc + (o shl 1)) and fPCMask, branch ? '':' not');
               end else begin
                  //fState('%s%c .%d [%06x]\t; Will%s branch\n', _set ? 'brbs' : 'brbc', _sreg_bit_name[s], o, (new_pc + (o shl 1)) and fPCMask, branch ? '':' not');
               end;}
               if (branch) then
               begin
                  Inc(cycle); // 2 cycles if taken, 1 otherwise then
                  new_pc := (new_pc + (o shl 1)) and fPCMask;
               end;
            end;
            $f800,
            $f900:
            begin // BLD – Bit Store from T into a Bit in Register 1111 100r rrrr 0bbb
               if opcode and 8 = 0 then
               begin
                  r := (opcode shr 4) and $1f; // register index
                  s := opcode and 7;
                  if fSREG[s_t] then
                     v := (fData[r] and (not (1 shl s))) or (1 shl s)
                  else
                     v := (fData[r] and (not (1 shl s))) or 0;
                  //fState('bld %s[%02x], $%02x := %02x\n', avr_regname(r), fData[r], 1 shl s, v);
                  SetGPR(r, v);
               end
               else
                  InvalidOpcode();
            end;
            $fa00,
            $fb00:
            begin // BST – Bit Store into T from bit in Register 1111 100r rrrr 0bbb
               if opcode and 8 = 0 then
               begin
                  r := (opcode shr 4) and $1f; // register index
                  s := opcode and 7;
                  //fState('bst %s[%02x], $%02x\n', avr_regname(r), fData[r], 1 shl s);
                  fSREG[S_T] := odd(fData[r] shr s);
               end
               else
                  InvalidOpcode();
            end;
            $fc00,
            $fe00:
            begin // SBRS/SBRC – Skip if Bit in Register is Set/Clear 1111 11sr rrrr 0bbb
               if opcode and 8 = 0 then
               begin
                 r := (opcode shr 4) and $1f; // register index
                 s := opcode and 7;
                 _set := (opcode and $0200) <> 0;
                 branch := (((fData[r] and (1 shl s)) <> 0) and _set) or ((not ((fData[r] and (1 shl s)) <> 0)) and (not _set));
                 //fState('%s %s[%02x], $%02x\t; Will%s branch\n', _set ? 'sbrs' : 'sbrc', avr_regname(r), fData[r], 1 shl s, branch ? '':' not');
                 if (branch) then
                 begin
                    if (Is32bitInstr(new_pc)) then
                    begin
                       new_pc := (new_pc + 4) and fPCMask;
                       Inc(cycle, 2);
                    end
                    else
                    begin
                       new_pc := (new_pc + 2) and fPCMask;
                       Inc(cycle);
                    end;
                 end;
               end
               else
                  InvalidOpcode();
            end;
            else
               InvalidOpcode();
         end;
      end;
      else
         InvalidOpcode();
   end;
   Inc(fCycles, cycle);

   // Service peripherals
   fEEPROM.updateCPUClock(fCycles);
   // Execute next instruction before triggering pending interrupts
   if fSREG[S_I] and fPendingIrq and not skipInterruptCheck then
     processInterrupts(new_pc);
   Result := new_pc;
end;

function TAvr.getRamSize: dword;
begin
  result := length(fData);
end;

function TAvr.getFlashSize: dword;
begin
  result := length(fFLASH);
end;

function TAvr.getEEPROMSize: word;
begin
  if Assigned(fEEPROM) then
    result := TEEPROM(fEEPROM).size
  else
     result := 0;
end;

procedure TAvr.queueInterrupt(const IrqIndex: byte);
begin
  if length(fIrqQueue) <= IrqIndex then
    SetLength(fIrqQueue, IrqIndex+1);
  fIrqQueue[IrqIndex] := true;
  fPendingIrq := true;
end;

procedure TAvr.clearInterrupt(const IrqIndex: byte);
begin
  if length(fIrqQueue) <= IrqIndex then
    SetLength(fIrqQueue, IrqIndex+1);
  fIrqQueue[IrqIndex] := false;
end;

procedure TAvr.WatchdogReset;
begin

end;

procedure TAvr.SPM;
var
   z: word;
begin
   z := fData[R_ZL] or (fData[R_ZH] shl 8);
   fFLASH[z] := fData[0];
   fFLASH[z + 1] := fData[1];
end;

procedure TAvr.Step(Count: longint);
var i: longint;
begin
   for i := 0 to Count - 1 do
   begin
     fPC := RunOne;
     if fPausedAtBreak then
       break;
   end;
end;

procedure TAvr.WriteFlash(const Data; Count, Offset: longint);
begin
   move(Data, fFLASH[Offset], Count);
end;

procedure TAvr.writeEEPROM(const Data: byte; const Address: word);
begin
   // Crunch data through EEPROM peripheral programming sequence
   // Set data
   fEEPROM.writeIO($40, Data);
   // Set address
   fEEPROM.writeIO($41, lo(Address));
   fEEPROM.writeIO($42, hi(Address));
   // Enable EEPROM master write bit
   fEEPROM.writeIO($3F, 4);
   // Trigger write bit
   fEEPROM.writeIO($3F, 2);
end;

function TAvr.readEEPROM(const Address: word): byte;
begin
   // Crunch data through EEPROM peripheral read sequence
   // Should wait in case EEPE is set, but at the moment this isn't implemented / no wait necessary
   // Set address
   fEEPROM.writeIO($41, lo(Address));
   fEEPROM.writeIO($42, hi(Address));
   // Set read bit
   fEEPROM.writeIO($3F, 1);
   // Read data register
   fEEPROM.readIO($40, result);
end;

procedure TAvr.LoadFlashBinary(const AFilename: string);
var
  fil: File;
  b: byte;
  count: word;
  sz: integer;
begin
   if FileExists(AFilename) then
   begin
      AssignFile(fil, AFilename);
      reset(fil,1);

      // Read up to flash end only - rest may be EEPROM content

      sz := FileSize(fil);
      if sz > length(fFLASH) then
        sz := length(fFLASH);
      BlockRead(fil, fFLASH[0], sz);

      // Read EEPROM, assume fPeripheral can only be EEPROM for now
      if (FileSize(fil) >= $810000) and Assigned(fEEPROM) then
      begin
        Seek(fil, $810000);
        count := 0;
        repeat
          BlockRead(fil, b, 1);
          // Now crunch data through EEPROM peripheral following programming sequence
          // Set data
          fEEPROM.writeIO($40, b);
          // Set address
          fEEPROM.writeIO($41, lo(count));
          fEEPROM.writeIO($42, hi(count));
          // Enable EEPROM master write bit
          fEEPROM.writeIO($3F, 4);
          // Trigger write bit
          fEEPROM.writeIO($3F, 2);

          inc(count);
        until EOF(fil) or (count >= 1024);  // hardcoded EEPROM size!
      end;
      CloseFile(fil);
   end;
end;

procedure TAvr.addDataWatch(AAddr, ARange: longword; readBreak: boolean;
  watchType: byte);
var
  i: integer;
  found: boolean;
  watchpoints: PDataBreakArray;
begin
  if readBreak then
    watchpoints := @fReadDataWatchpoints
  else
    watchpoints := @fWriteDataWatchpoints;

  i := 0;
  found := false;
  while (i < length(watchpoints^)) and not found do
  begin
    found := (watchpoints^[i].startAddress = AAddr) and
             (watchpoints^[i].range = ARange);
    inc(i);
  end;

  if not found then
  begin
    SetLength(watchpoints^, length(watchpoints^)+1);
    watchpoints^[length(watchpoints^)-1].startAddress := AAddr;
    watchpoints^[length(watchpoints^)-1].range := ARange;
    watchpoints^[length(watchpoints^)-1].watchType := watchType;
  end;
end;

procedure TAvr.removeDataWatch(AAddr, ARange: longword; readBreak: boolean;
  watchType: byte);
var
  i: integer;
  found: boolean;
  watchpoints: PDataBreakArray;
begin
  if readBreak then
    watchpoints := @fReadDataWatchpoints
  else
    watchpoints := @fWriteDataWatchpoints;

  i := 0;
  found := false;
  while (i < length(watchpoints^)) and not found do
  begin
    found := (watchpoints^[i].startAddress = AAddr) and
             (watchpoints^[i].range = ARange);
    inc(i);
    // i now points to after the found item
  end;

  if found then
  begin
    while (i > 0) and (i < length(watchpoints^)) do
    begin
      watchpoints^[i-1].startAddress := watchpoints^[i].startAddress;
      watchpoints^[i-1].range := watchpoints^[i].range;
      watchpoints^[i-1].watchType := watchpoints^[i].watchType;
      inc(i);
    end;
    SetLength(watchpoints^, length(watchpoints^)-1);
  end;
end;

procedure TAvr.clearDataWatchBreak;
begin
  fDataWatchBreak := false;
end;

procedure TAvr.clearBreakFlag;
begin
  fPausedAtBreak := false;
end;

constructor TAvr.Create(AFlashSize: longint; ARamSize: longint;
  AEEPROMSize: word; AVR6: Boolean);
var
  tmpArray: TBytes;
  i: integer;
begin
   inherited Create;

   setlength(fFLASH, AFlashSize);
   setlength(fData, ARamSize);

   fPC := 0;
   fExitRequested := false;
   fExitCode := 0;
   fPausedAtBreak := false;
   StopOnJmpCallToZero := false;
   if AVR6 then
     fPCMask:=$3fffff
   else
     fPCMask:=$ffff;

   fSRamStart := $100;  // previous hardcoded value, change to specific MCU value
   fIoStart := 32;      // previous hardcoded value, change for avrxmega or AVRrc
   UpdateExtendedRegAddresses;

   fEEPROM := TEEPROM.Create(self, AEEPROMSize);
   // Indexed by data address, so it also covers the 32 core registers.
   // ramStart can still change later, hence the length checks on access.
   SetLength(fIORegisterToPeripheralReference, fSRamStart);
   fEEPROM.registerIORegisters(tmpArray);
   for i := low(tmpArray) to high(tmpArray) do
     if (tmpArray[i] < fSRamStart) and (tmpArray[i] >= IoStart) then
       fIORegisterToPeripheralReference[tmpArray[i]] := fEEPROM
     else
       writeln('Unsupported IO register address: $', HexStr(tmpArray[i], 2));
end;

destructor TAvr.Destroy;
begin
  inherited Destroy;
  if Assigned(fEEPROM) then
    fEEPROM.Free;
end;

procedure TAvr.processInterrupts(var newPC: longword);
var
  i, index: word;
begin
  index := 0;
  i := 0;
  while (index = 0) and (i < length(fIrqQueue)) do
  begin
    if fIrqQueue[i] then
      index := i;
    inc(i);
  end;
  if (index = 0) then
    fPendingIrq := false
  else
  begin
    fSREG[S_I] := false;
    // push next instruction's PC as return address
    // Todo: check if 2/3 byte PC and push accordingly
    Push16(newPC shr 1);
    inc(fCycles, 4);
    if flashSize > 8192 then
    begin
      newPC := index * 4;
      inc(fCycles, 3);
    end
    else
    begin
      newPC := index * 2;
      inc(fCycles, 2);
    end;
  end;
end;

end.
