module AD_CAPTURE_FIFO (
    input  [11:0] data,
    input         aclr,
    input         rdclk,
    input         rdreq,
    input         wrclk,
    input         wrreq,
    output [11:0] q,
    output        wrfull
);

  dcfifo capture_fifo (
      .data      (data),
      .rdclk     (rdclk),
      .rdreq     (rdreq),
      .wrclk     (wrclk),
      .wrreq     (wrreq),
      .q         (q),
      .wrfull    (wrfull),
      .aclr      (aclr),
      .eccstatus (),
      .rdempty   (),
      .rdfull    (),
      .rdusedw   (),
      .wrempty   (),
      .wrusedw   ()
  );

  defparam
      capture_fifo.intended_device_family = "Cyclone IV E",
      capture_fifo.lpm_numwords = 4096,
      capture_fifo.lpm_showahead = "ON",
      capture_fifo.lpm_type = "dcfifo",
      capture_fifo.lpm_width = 12,
      capture_fifo.lpm_widthu = 12,
      capture_fifo.overflow_checking = "ON",
      capture_fifo.rdsync_delaypipe = 4,
      capture_fifo.underflow_checking = "ON",
      capture_fifo.use_eab = "ON",
      capture_fifo.wrsync_delaypipe = 4;

endmodule
