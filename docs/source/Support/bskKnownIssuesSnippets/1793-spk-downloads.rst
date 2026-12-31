- In Basilisk 2.9.0 through 2.13.0, an HTTP error page could be cached as an
  SPK. Basilisk now checks downloaded SPK headers and record sizes. Remove
  any affected file from the support-data cache to download it again.
